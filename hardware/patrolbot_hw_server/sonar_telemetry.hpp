#ifndef PATROLBOT_SONAR_TELEMETRY_HPP
#define PATROLBOT_SONAR_TELEMETRY_HPP

#include <algorithm>
#include <cmath>
#include <ostream>
#include <sstream>
#include "undock.hpp"

namespace patrolbot {

inline bool sonarAcquisitionValid(long age_ms, double range_mm, long limit_ms) {
  return limit_ms > 0 && limit_ms <= 500 && age_ms >= 0 && age_ms <= limit_ms &&
      std::isfinite(range_mm) && range_mm > 0;
}

// Caller holds the robot lock. Validate acquisitions, never a cached DOCK bool.
// Omit SONAR on failure so legacy bridges cannot publish a fresh empty cloud.
template <typename Robot>
void appendRearSonar(std::ostream& out, Robot& robot,
                     const UndockHardwareProfile& profile) {
  std::ostringstream points;
  long oldest_ms = 0;
  bool valid = profile.rear_sonar_mapping_valid &&
      !profile.rear_sonar_indices.empty() && profile.rear_sonar_fresh_ms > 0 &&
      profile.rear_sonar_fresh_ms <= 500;
  bool first = true;
  for (std::size_t i = 0; valid && i < profile.rear_sonar_indices.size(); ++i) {
    const int index = profile.rear_sonar_indices[i];
    if (index < 0 || index >= robot.getNumSonar() ||
        std::find(profile.rear_sonar_indices.begin(),
                  profile.rear_sonar_indices.begin() + i, index) !=
            profile.rear_sonar_indices.begin() + i) {
      valid = false;
      break;
    }
    auto* reading = robot.getSonarReading(index);
    if (!reading) { valid = false; break; }
    const long age_ms = reading->getTimeTaken().mSecSince();
    const double range = reading->getRange();
    if (!sonarAcquisitionValid(age_ms, range, profile.rear_sonar_fresh_ms)) {
      valid = false;
      break;
    }
    oldest_ms = std::max(oldest_ms, age_ms);
    if (range >= 4335.0) continue;  // Fresh no-echo still proves acquisition.
    const double x = (reading->getSensorX() + range * reading->getSensorDX()) / 1000.0;
    const double y = (reading->getSensorY() + range * reading->getSensorDY()) / 1000.0;
    if (!std::isfinite(x) || !std::isfinite(y)) { valid = false; break; }
    if (!first) points << ";";
    points << x << "," << y;
    first = false;
  }
  if (valid) out << "SONAR=" << points.str() << "|";
  out << "SONAR_AGE_MS=" << (valid ? oldest_ms : -1) << "|";
}

}  // namespace patrolbot
#endif
