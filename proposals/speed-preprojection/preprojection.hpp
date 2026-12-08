// OFFLINE synthetic callbacks only; never built into a shipped controller.
#ifndef PATROLBOT_PROPOSALS_PREPROJECTION_HPP_
#define PATROLBOT_PROPOSALS_PREPROJECTION_HPP_

#include "ceiling_admission.hpp"

namespace patrolbot::ceiling
{
// Common-factor scaling from the existing output guards / patch 0019. Reject
// invalid/reverse input; zero is a cap, never SpeedLimit's unlimited sentinel.
inline std::optional<Caps> limit_forward(Caps command, Caps caps)
{
  if (!within({command.linear, std::abs(command.angular)}, {0.26, 0.70}) ||
    !within(caps, {0.26, 0.70})) {return {};}
  double scale = std::min(
    command.linear > caps.linear ? caps.linear / command.linear : 1.0,
    std::abs(command.angular) > caps.angular ? caps.angular / std::abs(command.angular) : 1.0);
  auto output = Caps{command.linear * scale, command.angular * scale};
  if (!within({output.linear, std::abs(output.angular)}, caps)) {
    scale = std::nextafter(scale, 0.0);
    output = {command.linear * scale, command.angular * scale};
  }
  if (!within({output.linear, std::abs(output.angular)}, caps) ||
    (command.linear != 0 && output.linear == 0) ||
    (command.angular != 0 && output.angular == 0)) {return Caps{0, 0};}
  return output;
}

// Compute returns the FINAL regulated/rotate-to-heading candidate. Projection
// receives exactly the pair published, after capping, with no later mutation.
// false means NO publication, including zero; caller's stop path is independent.
template<typename Compute, typename Collision, typename Publish>
bool offline_cycle(
  const CeilingAdmission & admission, CeilingAdmission::Token goal,
  Compute && compute, Collision && collision, Publish && publish)
{
  return admission.with_goal_caps(goal, [&](Caps caps) {
      const auto output = limit_forward(compute(caps), caps);
      if (!output || collision(*output)) {return false;}
      publish(*output);
      return true;
    });
}
}  // namespace patrolbot::ceiling
#endif
