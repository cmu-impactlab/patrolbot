// Real cached Nav2 1.3.12 RPP computation; synthetic ownership, TF and costmap.
#undef NDEBUG
#include "preprojection.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include <cassert>
#include <iostream>

using namespace patrolbot::ceiling;

class GoalChecker : public nav2_core::GoalChecker
{
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & p, geometry_msgs::msg::Twist &) override
  {p.position.x = 0.05; return true;}
};

class OfflineRpp : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  int projected = 0;
  Caps collision_input{};
  void instrument()
  {
    assert(params_->use_collision_detection);
    collision_checker_->offline_projection_probe = [&](double x, double z) {
        ++projected;
        collision_input = {x, z};
      };
  }
  void reverse(bool value)
  {params_->use_rotate_to_heading = !value; params_->allow_reversing = value;}
  bool cycle(CeilingAdmission & admission, CeilingAdmission::Token goal,
    geometry_msgs::msg::PoseStamped pose, geometry_msgs::msg::Twist speed, Caps & sink)
  {
    return admission.with_goal_caps(goal, [&](Caps caps) {
        offline_goal_caps_ = caps;
        GoalChecker checker;
        try {
          const auto command = computeVelocityCommands(pose, speed, &checker);
          offline_goal_caps_.reset();
          // Synchronous vector sink stands in for publication, under owner lock.
          sink = {command.twist.linear.x, command.twist.angular.z};
          assert(sink.linear == collision_input.linear && sink.angular == collision_input.angular);
          return true;
        } catch (...) {offline_goal_caps_.reset(); throw;}
      });
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("offline_rpp");
    node->declare_parameter("FollowPath.desired_linear_vel", 0.26);
    node->declare_parameter("FollowPath.rotate_to_heading_angular_vel", 0.70);
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("offline_costmap");
    map->set_parameter(rclcpp::Parameter("robot_base_frame", "map"));
    map->set_parameter(rclcpp::Parameter("global_frame", "map"));
    assert(map->on_configure(rclcpp_lifecycle::State()) == nav2_util::CallbackReturn::SUCCESS);
    map->getCostmap()->resizeMap(200, 200, 0.02, -2, -2);
    map->getCostmap()->resetMap(0, 0, 200, 200);
    OfflineRpp ctrl;
    ctrl.configure(node, "FollowPath", tf, map);
    ctrl.activate();
    ctrl.instrument();
    CeilingAdmission admission(true);
    assert(admission.activate());
    std::array<CeilingAdmission::Token, 6> owners;
    for (std::size_t i = 0; i < owners.size(); ++i) {
      owners[i] = admission.attach(static_cast<Owner>(i));
    }
    auto session = admission.connect();
    auto ticket = admission.prepare(session, {0.12, 0.40}, CeilingAdmission::Clock::time_point::max());
    assert(admission.commit(ticket));
    auto goal = admission.enter(owners[1]);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.orientation.w = 1;
    auto path = [&](double x, double y) {
        nav_msgs::msg::Path p;
        p.header = pose.header;
        for (int i = 0; i <= 20; ++i) {
          auto point = pose;
          point.pose.position.x = x * i / 20;
          point.pose.position.y = y * i / 20;
          p.poses.push_back(point);
        }
        ctrl.setPlan(p);
      };
    Caps sink{-1, -1};
    geometry_msgs::msg::Twist speed;
    path(1.5, 0);
    assert(ctrl.cycle(admission, goal, pose, speed, sink));
    assert(std::abs(sink.linear - 0.12) < 1e-12 && sink.angular == 0);
    ctrl.setSpeedLimit(0.08, false);
    path(1.5, 0);
    assert(ctrl.cycle(admission, goal, pose, speed, sink));
    assert(std::abs(sink.linear - 0.08) < 1e-12);
    ctrl.setSpeedLimit(0.26, false);
    for (double sign : {-1., 1.}) {
      path(0, sign * 1.5);
      speed.angular.z = sign * 0.60;
      assert(ctrl.cycle(admission, goal, pose, speed, sink));
      assert(std::abs(sink.angular - sign * 0.40) < 1e-12 && sink.linear == 0);
    }
    speed.angular.z = 0;
    path(1.5, 0.5);
    assert(ctrl.cycle(admission, goal, pose, speed, sink));
    assert(sink.linear > 0 && sink.linear <= 0.12 && std::abs(sink.angular) <= 0.40);
    assert(admission.retire(session));
    path(1.5, 0);
    assert(ctrl.cycle(admission, goal, pose, speed, sink));
    assert(std::abs(sink.linear - 0.12) < 1e-12);
    // Real collision exception cannot reach the sink.
    const auto before = sink;
    map->getCostmap()->resetMapToValue(0, 0, 200, 200, nav2_costmap_2d::LETHAL_OBSTACLE);
    path(1.5, 0);
    bool collision = false;
    try {ctrl.cycle(admission, goal, pose, speed, sink);}
    catch (const nav2_core::NoValidControl &) {collision = true;}
    assert(collision && sink.linear == before.linear && sink.angular == before.angular);
    map->getCostmap()->resetMapToValue(0, 0, 200, 200, nav2_costmap_2d::FREE_SPACE);
    ctrl.reverse(true);
    path(-1.5, 0);
    const auto count = ctrl.projected;
    bool reverse = false;
    try {ctrl.cycle(admission, goal, pose, speed, sink);}
    catch (const nav2_core::NoValidControl &) {reverse = true;}
    assert(reverse && ctrl.projected == count);
    assert(admission.leave(goal));
    assert(!ctrl.cycle(admission, goal, pose, speed, sink));
    assert(!ctrl.cycle(admission, {}, pose, speed, sink));
    ctrl.reverse(false);
    path(1.5, 0);
    auto default_goal = admission.enter(owners[1]);
    assert(ctrl.cycle(admission, default_goal, pose, speed, sink));
    assert(sink.linear == 0.22 && sink.angular == 0.);
    assert(admission.leave(default_goal));
    auto zero_session = admission.connect();
    auto zero_ticket = admission.prepare(
      zero_session, {0., 0.}, CeilingAdmission::Clock::time_point::max());
    assert(admission.commit(zero_ticket));
    auto zero_goal = admission.enter(owners[1]);
    assert(ctrl.cycle(admission, zero_goal, pose, speed, sink));
    assert(sink.linear == 0. && sink.angular == 0.);
    assert(admission.leave(zero_goal));
    auto recovery = admission.enter(owners[3]);
    assert(!ctrl.cycle(admission, recovery, pose, speed, sink));
    admission.deactivate();
    assert(!ctrl.cycle(admission, recovery, pose, speed, sink));
    ctrl.deactivate();
    ctrl.cleanup();
    assert(map->on_cleanup(rclcpp_lifecycle::State()) == nav2_util::CallbackReturn::SUCCESS);
    std::cout << "PASS REAL Nav2 1.3.12 RPP: straight/curve/route/heading, actual collision "
      "input equals sink, collision refusal, reverse refusal, stale/missing/wrong owner, "
      "next-goal defaults and explicit zero\n";
  }
  rclcpp::shutdown();
}
