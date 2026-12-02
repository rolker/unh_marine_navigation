#ifndef MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_HPP_
#define MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_HPP_

#include <cmath>

namespace marine_nav_crabbing_path_follower
{

/// Outcome of the end-gate test (EndGateGoalChecker).
enum class EndGateResult
{
  kNotReached,       ///< before the gate, or past it outside the corridor
  kWithinTolerance,  ///< inside the xy_goal_tolerance radius of the goal
  kPastGate,         ///< across the gate and inside the corridor
};

/// MOOS "slip radius" style arrival test for the end of a survey line.
///
/// The gate is the line through the goal (gx, gy) perpendicular to the
/// direction `gate_yaw` (the direction of travel along the survey line at its
/// end). The vehicle (qx, qy) has reached the goal when either
///   - it is within `xy_goal_tolerance` of the goal (0 disables this), or
///   - it is on or past the gate (along-track offset >= 0) AND within
///     `corridor_half_width` of the line's extension (|cross-track| <=
///     corridor_half_width; 0 disables the gate).
/// `have_gate_direction` false (no usable direction) leaves only the radius.
/// Non-finite inputs never count as reached.
///
/// A boat that overshoots the end of a line (at speed, or pushed by a current)
/// is thereby done once it crosses the gate inside the corridor, instead of
/// having to turn back into a small radius. Outside the corridor the line is
/// not done: the boat is too far off the line for the end to count.
inline EndGateResult evaluateEndGate(
  double qx, double qy, double gx, double gy, double gate_yaw, bool have_gate_direction,
  double corridor_half_width, double xy_goal_tolerance)
{
  if (!(std::isfinite(qx) && std::isfinite(qy) && std::isfinite(gx) && std::isfinite(gy))) {
    return EndGateResult::kNotReached;
  }
  const double dx = qx - gx;
  const double dy = qy - gy;
  if (std::isfinite(xy_goal_tolerance) && xy_goal_tolerance > 0.0 &&
    std::hypot(dx, dy) <= xy_goal_tolerance)
  {
    return EndGateResult::kWithinTolerance;
  }
  if (!have_gate_direction || !std::isfinite(gate_yaw) ||
    !(std::isfinite(corridor_half_width) && corridor_half_width > 0.0))
  {
    return EndGateResult::kNotReached;
  }
  const double ux = std::cos(gate_yaw);
  const double uy = std::sin(gate_yaw);
  const double along = dx * ux + dy * uy;
  const double cross = -dx * uy + dy * ux;
  if (along >= 0.0 && std::abs(cross) <= corridor_half_width) {
    return EndGateResult::kPastGate;
  }
  return EndGateResult::kNotReached;
}

}  // namespace marine_nav_crabbing_path_follower

#endif  // MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_HPP_
