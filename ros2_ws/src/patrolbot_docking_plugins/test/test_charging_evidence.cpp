#include <gtest/gtest.h>

#include <limits>
#include <memory>

#include "patrolbot_docking_plugins/patrolbot_charging_dock.hpp"

namespace patrolbot_docking_plugins
{

// Exercise the real plugin without an executor, discovery queries or hardware services.
class PatrolBotChargingDockTest : public ::testing::Test
{
protected:
  using Response = patrolbot_interfaces::srv::ChargeRelease::Response;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    dock_.node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("charging_evidence_test");
    now_ = dock_.node_->now();
    dock_.state_received_ = dock_.battery_received_ = true;
    dock_.state_received_at_ = dock_.battery_received_at_ = now_;
    state().header.stamp = now_;
    state().link_connected = state().hardware_state_valid = true;
    state().charge_state_valid = state().dock_state_valid = true;
    state().charge_state = 2;
    state().dock_state = "DOCKED_CONFIRMED";
    state().session_generation = 7;
  }

  patrolbot_interfaces::msg::BaseState & state() { return dock_.state_; }
  bool fresh() { return dock_.telemetryFreshLocked(now_); }
  void stateAge(double age) { dock_.state_received_at_ = now_ - rclcpp::Duration::from_seconds(age); }
  void batteryAge(double age) { dock_.battery_received_at_ = now_ - rclcpp::Duration::from_seconds(age); }
  void stampAge(double age) { state().header.stamp = now_ - rclcpp::Duration::from_seconds(age); }
  void reply(uint64_t session = 7, double age = 0.0)
  {
    dock_.release_pending_ = true;
    dock_.release_request_id_ = "current-request";
    dock_.release_session_ = 7;
    dock_.release_started_at_ = now_ - rclcpp::Duration::from_seconds(age);
    auto response = std::make_shared<Response>();
    response->success = true;
    response->request_id = "current-request";
    response->session_generation = session;
    response->charge_state = 0;
    std::promise<std::shared_ptr<Response>> promise;
    dock_.release_future_ = promise.get_future().share();
    promise.set_value(response);
  }
  bool pending() { return dock_.release_pending_ || dock_.release_future_.valid(); }

  PatrolBotChargingDock dock_;
  rclcpp::Time now_{0, 0, RCL_ROS_TIME};
};

TEST_F(PatrolBotChargingDockTest, CurrentEvidencePreservesDockAndChargeStates)
{
  EXPECT_TRUE(fresh());
  EXPECT_TRUE(dock_.isDocked());
  EXPECT_TRUE(dock_.isCharging());
  EXPECT_FALSE(dock_.hasStoppedCharging());
  state().charge_state = 0;
  EXPECT_TRUE(dock_.hasStoppedCharging());
  EXPECT_TRUE(dock_.disableCharging());
}

TEST_F(PatrolBotChargingDockTest, RejectsFutureAndExpiredLocalReceipts)
{
  for (double age : {-0.1, 0.6}) {
    stateAge(age);
    EXPECT_FALSE(fresh());
    stateAge(0.0);
    batteryAge(age);
    EXPECT_FALSE(fresh());
    batteryAge(0.0);
  }
  stateAge(0.5);
  batteryAge(0.5);
  EXPECT_TRUE(fresh());
}

TEST_F(PatrolBotChargingDockTest, RejectsStaleFutureAndInvalidBaseFields)
{
  for (double age : {-0.1, 0.6}) {
    stampAge(age);
    EXPECT_FALSE(fresh());
  }
  stampAge(0.0);
  state().header.stamp.sec = -1;
  EXPECT_FALSE(fresh());
  stampAge(0.0);
  state().header.stamp.nanosec = 1000000000u;
  EXPECT_FALSE(fresh());
  stampAge(0.0);
  for (float age : {-0.1f, 0.6f, std::numeric_limits<float>::infinity(),
      std::numeric_limits<float>::quiet_NaN()})
  {
    state().telemetry_age = age;
    EXPECT_FALSE(fresh());
    EXPECT_FALSE(dock_.isDocked());
    EXPECT_FALSE(dock_.isCharging());
    state().charge_state = 0;
    EXPECT_FALSE(dock_.hasStoppedCharging());
    EXPECT_FALSE(dock_.disableCharging());
    state().charge_state = 2;
  }
  state().telemetry_age = 0.3f;
  stampAge(0.3);
  EXPECT_FALSE(fresh());  // Hardware age continues growing while BaseState is queued.
  stampAge(0.0);
  stateAge(0.3);
  EXPECT_FALSE(fresh());
  stateAge(0.0);
  EXPECT_TRUE(fresh());
}

TEST_F(PatrolBotChargingDockTest, AcceptsCurrentCorrelatedReply)
{
  reply();
  EXPECT_TRUE(dock_.disableCharging());
  EXPECT_FALSE(pending());
}

TEST_F(PatrolBotChargingDockTest, RejectsOldRequestSessionAfterNewBaseState)
{
  reply();
  state().session_generation = 8;
  EXPECT_FALSE(dock_.disableCharging());
  EXPECT_FALSE(pending());
  EXPECT_FALSE(dock_.hasStoppedCharging());
}

TEST_F(PatrolBotChargingDockTest, RejectsWrongReplySession)
{
  reply(8);
  EXPECT_FALSE(dock_.disableCharging());
  EXPECT_FALSE(pending());
}

TEST_F(PatrolBotChargingDockTest, RejectsFutureAndExpiredRequestReceipts)
{
  for (double age : {-1.0, 8.0}) {
    reply(7, age);
    EXPECT_FALSE(dock_.disableCharging());
    EXPECT_FALSE(pending());
  }
}

TEST_F(PatrolBotChargingDockTest, StaleTelemetryCannotReleaseWithCorrelatedReply)
{
  reply();
  state().telemetry_age = 1.0f;
  EXPECT_FALSE(dock_.disableCharging());
  EXPECT_FALSE(dock_.hasStoppedCharging());
}

TEST_F(PatrolBotChargingDockTest, DeactivateClearsPendingReply)
{
  reply();
  dock_.deactivate();
  EXPECT_FALSE(pending());
}

TEST_F(PatrolBotChargingDockTest, CleanupRequiresNewEvidence)
{
  reply();
  dock_.cleanup();
  EXPECT_FALSE(pending());
  EXPECT_FALSE(fresh());
}

}  // namespace patrolbot_docking_plugins
