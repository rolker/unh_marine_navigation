#ifndef MARINE_NAV_UTILITIES__AVOIDANCE_STATE_SINK_HPP_
#define MARINE_NAV_UTILITIES__AVOIDANCE_STATE_SINK_HPP_

namespace marine_nav_utilities
{

// Optional side channel from an avoidance decorator to the controller it wraps.
//
// marine_nav_avoidance_controller::AvoidanceController reshapes the followed
// path around obstacles and delegates to an inner ("primary")
// nav2_core::Controller. A primary that wants to know when the decorator is
// deliberately deviating from the nominal line (for example to pause a stall
// detector during a manoeuvre) implements this interface; the decorator finds
// it with a dynamic_cast on its primary, so nav2_core::Controller itself is
// unchanged and a primary that does not implement it keeps working.
//
// Contract: the decorator calls setAvoiding() once per control cycle, from
// computeVelocityCommands and BEFORE it delegates that cycle's
// computeVelocityCommands to the primary, with true while the cycle's path is
// a reshaped (deviating) one and false otherwise. It also calls
// setAvoiding(false) on deactivate, before it deactivates the primary.
//
// Threads: the per-cycle call runs on the controller_server's action
// execution thread (the one that calls computeVelocityCommands); the
// deactivate call runs on the lifecycle (executor) thread. In Nav2 Jazzy the
// controller_server's on_deactivate stops its action server and waits for the
// running goal's execution to finish before it deactivates the controllers,
// so the two calls do not overlap in practice. An implementer that reads the
// flag from another thread still stores it in a std::atomic<bool>.
class AvoidanceStateSink
{
public:
  virtual ~AvoidanceStateSink() = default;

  virtual void setAvoiding(bool avoiding) = 0;
};

}  // namespace marine_nav_utilities

#endif  // MARINE_NAV_UTILITIES__AVOIDANCE_STATE_SINK_HPP_
