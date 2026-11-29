#include "../sonar_telemetry.hpp"
#include <cassert>
#include <iostream>
#include <limits>

struct Time {
  long age;
  long mSecSince() const { return age; }
};
struct Reading {
  long age = 0;
  double range = 4335;
  double dx = -1;
  Time getTimeTaken() const { return Time{age}; }
  double getRange() const { return range; }
  double getSensorX() const { return -200; }
  double getSensorY() const { return 0; }
  double getSensorDX() const { return dx; }
  double getSensorDY() const { return 0; }
};
struct Robot {
  Reading readings[16];
  int missing = -1;
  int getNumSonar() const { return 16; }
  Reading* getSonarReading(int i) { return i == missing ? NULL : &readings[i]; }
};
std::string frame(Robot& robot, const patrolbot::UndockHardwareProfile& profile) {
  std::ostringstream out;
  patrolbot::appendRearSonar(out, robot, profile);
  return out.str();
}
int main() {
  patrolbot::UndockHardwareProfile profile;
  profile.rear_sonar_mapping_valid = true;
  profile.rear_sonar_indices = {11, 12, 13};  // Tracked target profile, no device access.
  Robot robot;
  robot.readings[0].age = 9000;  // Unmapped sensors cannot supply points or freshness.
  robot.readings[0].range = 100;
  assert(frame(robot, profile) == "SONAR=|SONAR_AGE_MS=0|");
  robot.readings[12].age = 500;
  assert(frame(robot, profile) == "SONAR=|SONAR_AGE_MS=500|");
  robot.readings[11].range = 100;  // Keep near-field echoes, never turn them into clear.
  assert(frame(robot, profile) == "SONAR=-0.3,0|SONAR_AGE_MS=500|");
  const std::string unavailable = "SONAR_AGE_MS=-1|";
  for (long age : {-1L, 501L, 2000L}) {
    robot.readings[13].age = age;
    assert(frame(robot, profile) == unavailable);  // No partial cloud either.
  }
  robot.readings[13].age = 0;
  for (double range : {-1., 0., std::numeric_limits<double>::quiet_NaN()}) {
    robot.readings[13].range = range;
    assert(frame(robot, profile) == unavailable);
  }
  robot.readings[13].range = 4335;
  robot.missing = 12;
  assert(frame(robot, profile) == unavailable);
  robot.missing = -1;
  robot.readings[11].dx = std::numeric_limits<double>::infinity();
  assert(frame(robot, profile) == unavailable);
  robot.readings[11].dx = -1;
  for (std::vector<int> indices : {std::vector<int>{}, {11, 12, 16}, {11, 12, -1}, {11, 12, 12}}) {
    profile.rear_sonar_indices = indices;
    assert(frame(robot, profile) == unavailable);
  }
  profile.rear_sonar_indices = {11, 12, 13};
  profile.rear_sonar_mapping_valid = false;
  assert(frame(robot, profile) == unavailable);
  profile.rear_sonar_mapping_valid = true;
  for (long limit : {0L, -1L, 501L}) {
    profile.rear_sonar_fresh_ms = limit;
    assert(frame(robot, profile) == unavailable);
  }
  std::cout << "sonar telemetry checks passed\n";
}
