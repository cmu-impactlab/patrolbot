#include "recovery_budget.hpp"
#include "private_retirement.hpp"

#include <climits>

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/decorator_node.h"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_behavior_tree/plugins/action/follow_path_action.hpp"

namespace patrolbot::offline
{
namespace
{

using FollowPath = nav2_msgs::action::FollowPath;
constexpr auto budget_key = "patrolbot_offline_recovery_budget";
constexpr auto navigation_key = "patrolbot_navigation_goal_id";
constexpr auto path_key = "patrolbot_path_goal_id";
constexpr FollowPath::Result::_error_code_type budget_expired_code = 910;

class FrozenRecoveryGuard : public BT::DecoratorNode
{
public:
  FrozenRecoveryGuard(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    budget_(std::make_shared<RecoveryBudget>(std::chrono::seconds(60)))
  {
    const char * isolated = std::getenv("PATROLBOT_ISOLATED_TEST");
    if (isolated == nullptr || std::string(isolated) != "1") {
      throw std::runtime_error("FrozenRecoveryGuard is an isolated fixture only");
    }
    config.blackboard->set(budget_key, budget_);
    const auto fence = getInput<bool>("fence_motion");
    if (fence && fence.value()) {
      const char * value = std::getenv("PATROLBOT_RETIRE_FD");
      char * end = nullptr;
      const long fd = value ? std::strtol(value, &end, 10) : -1;
      if (!value || end == value || *end != '\0' || fd < 0 || fd > INT_MAX) {
        throw std::runtime_error("Missing private retirement capability");
      }
      fence_ = std::make_unique<PrivateRetirement>(static_cast<int>(fd));
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::OutputPort<FollowPath::Result::_error_code_type>("error_code_id", "Budget failure"),
      BT::InputPort<bool>("fence_motion", false, "Require the synthetic output fence"),
    };
  }

  BT::NodeStatus tick() override
  {
    RecoveryBudget::GoalId navigation{};
    if (!config().blackboard->get(navigation_key, navigation) ||
      navigation == RecoveryBudget::GoalId{})
    {
      throw std::runtime_error("Recovery budget probe requires the navigator UUID");
    }
    budget_->select_navigation(navigation);
    const bool expired = budget_->expired(RecoveryBudget::Clock::now());
    retirement_started_ = retirement_started_ || (fence_ && expired);
    if (retirement_started_ || expired) {
      if (fence_ && !fence_->confirm(navigation)) {
        // Never dispatch another child or return a stop result while the
        // output authority has not confirmed retirement.
        setStatus(BT::NodeStatus::RUNNING);
        return BT::NodeStatus::RUNNING;
      }
      haltChild();
      setOutput("error_code_id", budget_expired_code);
      const auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
      RCLCPP_WARN(node->get_logger(), "Offline no-progress recovery budget expired");
      return BT::NodeStatus::FAILURE;
    }

    setStatus(BT::NodeStatus::RUNNING);
    const auto outcome = child_node_->executeTick();
    if (outcome == BT::NodeStatus::SUCCESS || outcome == BT::NodeStatus::FAILURE) {
      resetChild();
    }
    return outcome;
  }

private:
  std::shared_ptr<RecoveryBudget> budget_;
  bool retirement_started_{false};
  std::unique_ptr<PrivateRetirement> fence_;
};

class ObservedFollowPath : public nav2_behavior_tree::FollowPathAction
{
public:
  ObservedFollowPath(const std::string & name, const BT::NodeConfiguration & config)
  : nav2_behavior_tree::FollowPathAction(name, "follow_path", config)
  {
    // This topic belongs to the sole synthetic motion owner in the loopback
    // fixture. It is not a substitute for production odometry ownership.
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    progress_subscription_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/patrolbot_test/recovery_budget_progress", rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr sample) {
        progress_ = std::move(sample);
      }, options);
  }

  void on_tick() override
  {
    budget()->stop_following();
    progress_.reset();
    nav2_behavior_tree::FollowPathAction::on_tick();
    attempt_navigation_ = config().blackboard->get<RecoveryBudget::GoalId>(path_key);
  }

  void on_wait_for_result(std::shared_ptr<const FollowPath::Feedback> feedback) override
  {
    const auto status = goal_handle_->get_status();
    if (status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
      status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED)
    {
      observe_progress();
    }
    const auto navigation = config().blackboard->get<RecoveryBudget::GoalId>(path_key);
    nav2_behavior_tree::FollowPathAction::on_wait_for_result(feedback);
    if (goal_updated_ &&
      (status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
      status == action_msgs::msg::GoalStatus::STATUS_EXECUTING))
    {
      // The base class immediately requests a new child goal in this case.
      attempt_navigation_ = navigation;
    }
  }

  BT::NodeStatus on_aborted() override
  {
    budget()->stop_following();
    if (goal_handle_ && result_.result && result_.goal_id == goal_handle_->get_goal_id() &&
      result_.result->error_code == FollowPath::Result::FAILED_TO_MAKE_PROGRESS)
    {
      budget()->progress_failed(attempt_navigation_, RecoveryBudget::Clock::now());
    }
    return nav2_behavior_tree::FollowPathAction::on_aborted();
  }

  BT::NodeStatus on_success() override
  {
    budget()->stop_following();
    return nav2_behavior_tree::FollowPathAction::on_success();
  }

  void halt() override
  {
    budget()->stop_following();
    nav2_behavior_tree::FollowPathAction::halt();
  }

private:
  std::shared_ptr<RecoveryBudget> budget() const
  {
    return config().blackboard->get<std::shared_ptr<RecoveryBudget>>(budget_key);
  }

  void observe_progress()
  {
    constexpr std::uint64_t fixture_origin = 1;
    const auto now = RecoveryBudget::Clock::now();
    const auto child = goal_handle_->get_goal_id();
    auto policy = budget();
    policy->start_following(attempt_navigation_, child, fixture_origin, now, true);
    auto sample = std::move(progress_);
    if (sample && sample->header.frame_id == "odom") {
      auto child_id = rclcpp_action::to_string(child);
      child_id.erase(std::remove(child_id.begin(), child_id.end(), '-'), child_id.end());
      // The synthetic server tags its sample with the actual executing child.
      // Its DDS status can arrive before the client installs the goal handle.
      if (sample->child_frame_id != "fixture_follow_path_" + child_id) {
        return;
      }
      const auto stamp = rclcpp::Time(sample->header.stamp, node_->get_clock()->get_clock_type());
      const auto age = std::chrono::nanoseconds((node_->now() - stamp).nanoseconds());
      if (age >= std::chrono::nanoseconds::zero() && age <= std::chrono::milliseconds(500)) {
        const auto & position = sample->pose.pose.position;
        if (policy->observe_progress({
            attempt_navigation_, child, fixture_origin, now - age, position.x, position.y}, now))
        {
          RCLCPP_INFO(node_->get_logger(), "Offline FollowPath progress cleared recovery budget");
        }
      }
    }
  }

  RecoveryBudget::GoalId attempt_navigation_{};
  nav_msgs::msg::Odometry::ConstSharedPtr progress_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr progress_subscription_;
};

}  // namespace
}  // namespace patrolbot::offline

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<patrolbot::offline::FrozenRecoveryGuard>("FrozenRecoveryGuard");
  factory.registerNodeType<patrolbot::offline::ObservedFollowPath>("ObservedFollowPath");
}
