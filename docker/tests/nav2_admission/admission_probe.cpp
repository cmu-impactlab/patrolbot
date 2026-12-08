// Isolated action admission only: no velocity publisher, controller or hardware.
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_util/simple_action_server.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/back_up.hpp"

using namespace std::chrono_literals;

template<class Predicate>
void until(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!predicate()) {
    assert(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(2ms);
  }
}

struct Reservation
{
  std::atomic<bool> live{true};
};

// UUIDs only index the server's captured record. Possessing a UUID cannot
// construct the check closure or put a reservation into this private slot.
struct Ingress
{
  std::mutex mutex;
  std::shared_ptr<Reservation> pending;
  std::atomic<unsigned> reservations{0};

  std::shared_ptr<Reservation> reserve()
  {
    std::lock_guard<std::mutex> lock(mutex);
    assert(!pending);
    pending = std::make_shared<Reservation>();
    ++reservations;
    return pending;
  }

  std::function<bool()> take()
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto record = std::exchange(pending, nullptr);
    if (!record) {return {};}
    return [record]() {return record->live.load();};
  }
};

template<class Action>
class Dispatch : public nav2_behavior_tree::BtActionNode<Action>
{
public:
  using Base = nav2_behavior_tree::BtActionNode<Action>;
  using Base::Base;
  void send() {this->send_new_goal();}
  bool poll()
  {
    auto elapsed = 0ms;
    return this->is_future_goal_handle_complete(elapsed);
  }
};

template<class Action>
void exercise(const std::string & name)
{
  auto node = std::make_shared<rclcpp::Node>(name);
  using Server = nav2_util::SimpleActionServer<Action>;
  std::shared_ptr<Server> server;
  Ingress ingress;
  std::atomic<unsigned> executed{0};
  std::atomic<bool> release{false};
  server = std::make_shared<Server>(node, name, [&]() {
      ++executed;
      until([&]() {return release.load() || server->is_cancel_requested();});
      server->succeeded_current();
    }, nullptr, 500ms, true);
  server->set_admission_factory([&]() {return ingress.take();});
  server->activate();

  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  config.blackboard->set("node", node);
  config.blackboard->set("bt_loop_duration", 10ms);
  config.blackboard->set("server_timeout", 1000ms);
  config.blackboard->set("cancel_timeout", 1000ms);
  config.blackboard->set("wait_for_service_timeout", 3000ms);
  Dispatch<Action> bt("probe", name, config);
  std::shared_ptr<Reservation> first;
  bt.set_dispatch_reservation([&]() -> std::function<bool()> {
      first = ingress.reserve();
      return [record = first]() {return record->live.load();};
    });
  bt.send();
  until([&]() {return bt.poll();});
  until([&]() {return executed == 1;});
  assert(ingress.reservations == 1);

  auto client = rclcpp_action::create_client<Action>(node, name);
  assert(client->wait_for_action_server(3s));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto get = [&](auto future) {
      assert(executor.spin_until_future_complete(future, 3s) == rclcpp::FutureReturnCode::SUCCESS);
      return future.get();
    };
  // Direct action traffic without a pre-dispatch capability is refused.
  assert(!get(client->async_send_goal(typename Action::Goal{})));
  assert(executed == 1);

  // A direct dispatch reserves first, then becomes pending behind the BT child.
  auto pending = ingress.reserve();
  auto handle = get(client->async_send_goal(typename Action::Goal{}));
  assert(handle);
  until([&]() {return server->is_preempt_requested();});
  pending->live = false;
  release = true;
  auto result = get(client->async_get_result(handle));
  assert(result.code == rclcpp_action::ResultCode::ABORTED);
  assert(executed == 1);  // no execution or pending promotion of retired work

  // A new BT dispatch owns a different record. A late old close cannot revoke it.
  until([&]() {return !server->is_running();});
  auto old = first;
  release = false;
  bt.send();
  until([&]() {return bt.poll();});
  until([&]() {return executed == 2;});
  old->live = false;
  assert(first != old && first->live);
  release = true;
  until([&]() {return !server->is_running();});

  // Reserve in the actual BT dispatch, but withhold response processing until
  // retirement. The captured record survives independently of the future.
  release = false;
  bt.send();
  until([&]() {return executed == 3;});
  first->live = false;
  bool rejected = false;
  until([&]() {
      try {bt.poll();} catch (const std::runtime_error &) {rejected = true;}
      return rejected;
    });
  release = true;
  until([&]() {return !server->is_running();});
  server->deactivate();
  std::cout << name << ": BT reservation, direct refusal, pending retirement, "
            << "fresh replacement and delayed response passed\n";
}

int main(int argc, char ** argv)
{
  assert(std::getenv("PATROLBOT_ISOLATED_TEST") &&
    std::string(std::getenv("PATROLBOT_ISOLATED_TEST")) == "1");
  rclcpp::init(argc, argv);
  exercise<nav2_msgs::action::FollowPath>("offline_follow_path");
  exercise<nav2_msgs::action::BackUp>("offline_backup");
  rclcpp::shutdown();
}
