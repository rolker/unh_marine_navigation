#ifndef MARINE_NAV_CRABBING_PATH_FOLLOWER_CRABBING_PATH_FOLLOWER_H
#define MARINE_NAV_CRABBING_PATH_FOLLOWER_CRABBING_PATH_FOLLOWER_H

#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
//#include "project11/pid.h"
#include "control_toolbox/pid_ros.hpp"
#include "std_msgs/msg/float32.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "marine_control/control_server.hpp"
#include "marine_nav_crabbing_path_follower/stall_monitor.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "marine_nav_utilities/avoidance_state_sink.hpp"

namespace marine_nav_crabbing_path_follower
{

// Declare `<name>.default_speed` (the commanded survey speed) on `node` with a
// FloatingPointRange descriptor so the marine_control panel renders it as a
// bounded float. Kept separate from declareCrabbingControlParams below because
// default_speed already has bespoke configure-time validation + graceful
// fallback (invalid YAML/launch values fall back rather than aborting bring-up);
// the range is deliberately permissive ([0, 20] m/s — wider than any realistic
// survey-USV speed) so that fallback is preserved for every physically
// meaningful value and only a self-contradictory out-of-range override fails
// loudly at declare (matching the avoidance sibling's stance). Free function so
// the gtest can declare default_speed identically without a full configure().
void declareCrabbingDefaultSpeed(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);

// Declare the live operator-tunable parameters on `node` under `<name>.*`, each
// with a FloatingPointRange descriptor whose bounds come from a startup-only
// companion parameter `<name>.<tunable>_range` ([min, max] array) so platforms
// can customise them. A malformed range falls back to a built-in default
// (warned). Mirrors marine_nav_avoidance_controller::declareAvoidanceControlParams.
// Excludes default_speed (handled by declareCrabbingDefaultSpeed). Free function
// so the gtest can exercise the real declaration logic without a full nav2
// controller_server bring-up.
void declareCrabbingControlParams(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);

// Bind the live crabbing tunables (declared by declareCrabbingDefaultSpeed +
// declareCrabbingControlParams) to `server` as marine_control controls, with
// their units and UI groups. Binds default_speed plus the fourteen tunables.
void bindCrabbingControls(marine_control::ControlServer & server, const std::string & name);

// Declare the stall-monitor parameters (`<name>.stall.*`, see
// stall_monitor.hpp) on `node`, each double with a FloatingPointRange
// descriptor and dynamic typing (an integer YAML value is coerced, not a
// bring-up failure). They are live through the follower's on-set-parameters
// callback and deliberately NOT bound to the marine_control panel. Free
// function so the gtest can declare them without a full configure().
void declareCrabbingStallParams(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);

class CrabbingPathFollower : public nav2_core::Controller,
  public marine_nav_utilities::AvoidanceStateSink
{
public:
  CrabbingPathFollower() = default;
  ~CrabbingPathFollower() override = default;

  void configure(
    const marine_nav_utilities::nav2_compat::PluginNode::WeakPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> tf_buffer,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Nav2 after Jazzy: the controller server's path handler transforms and
  // prunes the plan, and hands the controller the raw plan on arrival
  // (newPathReceived) and the handler's local plan every cycle. The follower
  // keeps its own cursor on the raw plan (per-pose stamps set segment speed),
  // as on Jazzy: newPathReceived is setPlan, and the five-argument
  // computeVelocityCommands ignores the transformed plan and goal.
  void newPathReceived(const nav_msgs::msg::Path & raw_global_path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker,
    const nav_msgs::msg::Path & transformed_global_plan,
    const geometry_msgs::msg::PoseStamped & global_goal) override;

  // Jazzy's entry points, kept (not virtual here) for the avoidance decorator
  // and the tests.
  void setPlan(const nav_msgs::msg::Path & path);

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker);
#else
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
#endif

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  /// AvoidanceStateSink: the avoidance decorator reports, once per cycle and
  /// before delegating computeVelocityCommands, whether it is deviating. While
  /// it is, the stall rules are paused (Rule 3, up to stall.max_avoid_hold_s).
  void setAvoiding(bool avoiding) override;

protected:
  /// The control law proper; computeVelocityCommands wraps it to log the
  /// cursor and plan context before rethrowing an exception.
  geometry_msgs::msg::TwistStamped computeVelocityCommandsImpl(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker);

  /// The command past the end of the path (scanForward reported done, so the
  /// goal checker has not accepted the boat yet): with past_end_speed_factor_
  /// above 0, steer to the final pose at the reduced past-end speed; at 0 (the
  /// default), cmd_vel untouched (the zero command). `commanded_speed` is the
  /// default_speed / speed-limit value of this cycle. Fills cmd_vel's twist
  /// and returns it.
  geometry_msgs::msg::TwistStamped pastEndCommand(
    const geometry_msgs::msg::PoseStamped & pose_in_plan, double commanded_speed,
    geometry_msgs::msg::TwistStamped cmd_vel);

  void publish_visualization(const geometry_msgs::msg::TwistStamped & cmd_vel);

  /// Feed the stall monitor with this cycle's command and geometry; throws
  /// nav2_core::FailedToMakeProgress on a (latched) verdict. Logs one ERROR per
  /// verdict.
  void checkStall(
    const geometry_msgs::msg::TwistStamped & cmd_vel, nav2_core::GoalChecker * goal_checker);

  /// The monitor configuration from the live stall.* atomics.
  StallConfig stallConfig() const;

  /// The atomic behind a stall.* double tunable ("stall.progress_window_s"...),
  /// or nullptr for an unknown suffix.
  std::atomic<double> * stallTarget(const std::string & suffix);

  marine_nav_utilities::nav2_compat::PluginNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_ {rclcpp::get_logger("CrabbingPathFollower")};
  rclcpp::Clock::SharedPtr clock_;

  // Atomic because the parameter-service callback (rclcpp services thread)
  // writes this while computeVelocityCommands (controller-server compute
  // thread) reads it. Plain `double` would be UB per the C++ memory model.
  std::atomic<double> desired_speed_{0.0};
  double speed_limit_ = -1.0;
  bool speed_limit_is_percentage_ = false;


  double transform_tolerance_ {0.0};

  int current_segment_ = -1;
  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;

  std::shared_ptr<control_toolbox::PidROS> pid_;
  rclcpp::Time last_update_time_;
  rclcpp::Duration pid_reset_threshold_ {1, 0};

  // Inner heading loop: angular.z = clamp(heading_rate_gain_ * heading_error,
  // ±max_yaw_rate_). Defaults reproduce the historical behaviour (gain 1.0,
  // clamp at ±pi == the previous ZeroCentered wrap). The velocity_smoother
  // still enforces the physical rate/accel limits downstream — this clamp is a
  // controller-level safety bound, not a replacement.
  //
  // These are live-tunable via `ros2 param set` (the parameter callback below
  // validates + updates them), so they are `std::atomic` for the same reason as
  // desired_speed_: the param-service thread writes while computeVelocityCommands
  // reads on the controller thread.
  std::atomic<double> heading_rate_gain_{1.0};
  std::atomic<double> max_yaw_rate_{M_PI};

  // Pure-pursuit look-ahead. When the effective distance is > 0 the base
  // heading aims at a point that far ahead on the path (anticipates bends)
  // instead of the local segment azimuth. lookahead_time_ > 0 makes the
  // distance speed-scaled: L = max(lookahead_min_distance_, V * time).
  // Look-ahead is OFF by default: lookahead_distance_ and lookahead_time_ are
  // both 0, so the base heading stays the segment azimuth (historical
  // behaviour) until tuned. lookahead_min_distance_ (1.0) is only a floor that
  // applies once lookahead_time_ > 0. With look-ahead on, set the cross-track
  // PID to I-only (the look-ahead distance becomes the cross-track-tightness
  // dial; I keeps the current crab).
  std::atomic<double> lookahead_distance_{0.0};
  std::atomic<double> lookahead_time_{0.0};
  std::atomic<double> lookahead_min_distance_{1.0};

  // Progress-preserving localization: keep the segment cursor across the
  // per-cycle setPlan re-issues from the avoidance decorator, resetting only
  // when the goal (final pose) moves more than this — i.e. a genuinely new
  // line. Stops the cross-track reference snapping backward during a weave.
  // have_last_goal_/last_goal_ are touched only by setPlan (controller thread),
  // so they stay plain; the tolerance is live-tunable, hence atomic.
  bool have_last_goal_ = false;
  geometry_msgs::msg::Point last_goal_;
  std::atomic<double> new_plan_goal_tolerance_{1.0};

  // Cross-track-error slew limiter (#66). Caps how fast the cross-track error
  // fed to the PID may change (m/s) so a discontinuous reference step — a
  // planner replan or the avoidance decorator reshaping the line under the boat
  // — is ramped in rather than slamming the controller into an over-correction
  // (the hunting / 360-loop family). Genuine lateral drift changes at most at
  // boat speed, well under a sane rate, so real tracking is untouched. 0.0
  // disables (the default; historical behaviour until tuned). The rate is
  // live-tunable, hence atomic; slewed_cross_track_error_ / slew_initialized_
  // are control-loop state touched only in computeVelocityCommands, so plain.
  std::atomic<double> cross_track_error_slew_rate_{0.0};
  double slewed_cross_track_error_{0.0};
  bool slew_initialized_{false};

  // Cross-track gain schedule (speed-normalization, #76). The outer cross-track
  // loop's effective gain is proportional to commanded speed v (ė ≈ v·sin(crab)),
  // so fixed PID gains lose stability margin as speed rises — a speed-dependent
  // cross-track limit cycle (Lake Massabesic, unh_echoboats_project11#289).
  // Scaling the PID output crab_angle by gain_ref_speed / max(v, v_min) cancels
  // that plant gain v, holding the closed-loop response constant across speed.
  // pid_gain_ref_speed_ = 0.0 DISABLES it (the default; no behavior change until a
  // platform opts in, mirroring lookahead_time_ = 0). pid_gain_v_min_ floors the
  // divisor so creep / station-keep (v → 0) can't blow the gain up or divide by
  // zero; its validator enforces > 0 (a floor of 0 would re-admit the blow-up).
  // Both are live-tunable via the parameter callback, hence atomic (param-service
  // thread writes while computeVelocityCommands reads on the controller thread).
  std::atomic<double> pid_gain_ref_speed_{0.0};
  std::atomic<double> pid_gain_v_min_{0.5};

  // Turn-speed regulation (#87). computeVelocityCommands commands
  // linear.x = target_speed / cos(crab_angle); when the cross-track PID drives a
  // large crab angle on a turn, that division inflates the surge exactly when the
  // boat is turning hardest (+18% commanded surge, +60% modelled current draw in
  // turns vs. straights; field data 2026-06-30). turnSpeedFactor() pre-multiplies
  // target_speed by clamp(1 - |crab_angle| / turn_speed_max_crab_deg_,
  // turn_speed_min_factor_, 1.0) to counter that inflation, slowing the boat in
  // proportion to how hard it is crabbing.
  // turn_speed_max_crab_deg_ = 0.0 DISABLES it (the default; no behavior change
  // until a platform opts in, mirroring pid_gain_ref_speed_ = 0). When enabled,
  // turn_speed_min_factor_ (default 0.3) floors the factor so the boat never
  // stalls mid-turn — 30% of target_speed at maximum regulation. Both are
  // live-tunable via the parameter callback, hence atomic (param-service thread
  // writes while computeVelocityCommands reads on the controller thread).
  std::atomic<double> turn_speed_max_crab_deg_{0.0};
  std::atomic<double> turn_speed_min_factor_{0.3};

  // Anticipatory curvature regulation (#89). The crab-angle factor above is
  // reactive — it slows the boat only once the PID is already holding a large
  // crab into a turn. This factor is the anticipatory half: it fits the
  // circumscribed-circle radius through three PATH-REFERENCED points ahead of the
  // boat (the along-track projection onto the current segment, a half-lookahead
  // point, and the full-lookahead point — all from lookaheadPoint()), then slows
  // the boat *before* the apex of a tight bend. The two regulators compose via
  // min(), so both regimes apply simultaneously. Using on-path points (not the
  // boat's raw position) keeps curvature a pure property of the path, so
  // cross-track error can't inflate it and double-count with the crab regulator.
  // turn_speed_curvature_min_radius_ is the radius (m) below which regulation
  // engages; 0.0 DISABLES it (the default; no behavior change until a platform
  // opts in, mirroring turn_speed_max_crab_deg_ = 0). It reuses
  // turn_speed_min_factor_ as its floor (one shared "slowest I'll go in a turn"
  // knob). Live-tunable via the parameter callback, hence atomic.
  std::atomic<double> turn_speed_curvature_min_radius_{0.0};

  // Past the end of the path (2026-10-22). When scanForward reports the boat
  // past the end of the last segment and the goal is not reached, the follower
  // can steer to the final pose (path_geometry.hpp pastEndSteering) instead of
  // commanding zero: the bearing to the final pose through the heading loop,
  // at past_end_speed_factor_ of the path speed when pointing at it, down to
  // past_end_min_speed_factor_ with the final pose abeam or behind (so the boat
  // slows to turn back). past_end_speed_factor_ = 0, the default until
  // unh_marine_navigation#122 is decided (field value 0.5), is the zero
  // command.
  // Live-tunable via the parameter callback, hence atomic. past_end_active_ is
  // controller-thread state: set while the boat is past the end, so the cycle
  // that finds it back alongside the line logs that once.
  std::atomic<double> past_end_speed_factor_{0.0};
  std::atomic<double> past_end_min_speed_factor_{0.25};
  bool past_end_active_{false};

  // Stall detection (stall_monitor.hpp). The stall.* tunables are live via the
  // parameter callback, hence atomic. The avoiding flag is atomic too: the
  // decorator sets it every cycle on the control thread, and both deactivate()s
  // clear it on the lifecycle thread (avoidance_state_sink.hpp). The monitor
  // itself and the per-cycle geometry below are touched on the controller
  // thread (computeVelocityCommands / setPlan), so they stay plain.
  // Off by default until unh_marine_navigation#122 (who decides a line is
  // finished) is decided; the stall.* values below are the field's.
  std::atomic<bool> stall_enabled_{false};
  std::atomic<double> stall_progress_window_s_{30.0};
  std::atomic<double> stall_min_progress_m_{10.0};
  std::atomic<double> stall_zero_command_timeout_s_{5.0};
  std::atomic<double> stall_min_command_speed_{0.05};
  std::atomic<double> stall_max_avoid_hold_s_{120.0};
  std::atomic<double> stall_at_goal_timeout_s_{30.0};
  std::atomic<double> stall_restart_gap_s_{2.0};
  StallMonitor stall_monitor_;
  std::atomic<bool> avoiding_{false};
  // stall_enabled_ as read once at the start of this cycle
  // (computeVelocityCommands), so the pose work and checkStall of one cycle
  // agree even if a SetParameters update lands mid-cycle.
  bool cycle_stall_enabled_{false};
  // Set by computeVelocityCommandsImpl on every return path for checkStall:
  // the distance to go (path_geometry.hpp distanceToGo; NaN, which the stall
  // monitor takes as no information, when this cycle had no good pose) and
  // the boat's position in the plan frame (valid only when cycle_have_pose_).
  double cycle_distance_to_go_{std::numeric_limits<double>::quiet_NaN()};
  bool cycle_have_pose_{false};
  geometry_msgs::msg::Point cycle_position_;
  // Time (clock_, s) of the last past-the-end INFO line, for its per-instance
  // 10 s throttle, and of the last "back alongside" INFO line, for its 5 s
  // one; -inf until the first one.
  double last_past_end_log_s_{-HUGE_VAL};
  double last_back_alongside_log_s_{-HUGE_VAL};

  bool visualize_ = false;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr visualization_publisher_;

  // Live updates to `default_speed` via the node's parameter service —
  // without this `desired_speed_` is captured once at configure() and
  // never updated.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_cb_handle_;

  // marine_control panel namespace for this controller's control topics
  // (~/control/<namespace>/state|change), read from
  // `<plugin_name_>.marine_control.namespace` in configure(). Defaults to
  // plugin_name_, which reproduces the standalone topic layout byte-for-byte.
  // When this follower is wrapped under the SAME plugin name (e.g. by
  // marine_nav_avoidance_controller, which configures + activates its inner
  // controller as plugin_name_), the deployment sets this to a distinct value so
  // the inner ControlServer and the wrapper's ControlServer don't both advertise
  // on identical topics (two state publishers -> an incoherent panel set).
  std::string marine_control_namespace_;

  // Boat-side marine_control server, attached to the parent controller_server
  // node. Publishes the live tunables as bridgeable controls and applies
  // operator changes via the validated parameter path (the same atomics the
  // on-set-parameters callback writes, so the marine_control `change` path and
  // `ros2 param set` stay consistent). Lives only while the controller is active
  // (created in activate, reset in deactivate/cleanup).
  std::shared_ptr<marine_control::ControlServer> control_server_;
};


} // namespace marine_nav_crabbing_path_follower

#endif