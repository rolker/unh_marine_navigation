#include "marine_nav_crabbing_path_follower/crabbing_path_follower.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include "marine_nav_crabbing_path_follower/path_geometry.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "marine_nav_utilities/gz4d/angles.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace nav2_compat = marine_nav_utilities::nav2_compat;

namespace marine_nav_crabbing_path_follower
{

namespace
{
// Single source of truth for the fourteen live operator-tunable parameters exposed
// through marine_control (default_speed is handled separately — see
// declareCrabbingDefaultSpeed). For each: the value default, the built-in
// fallback range [min, max], panel units, UI group, and help text. Both
// declareCrabbingControlParams (declares them with descriptors) and
// bindCrabbingControls (binds them to the marine_control server) iterate this,
// so a parameter is never declared and bound out of sync. The [min, max] bounds
// mirror the lower-bound validation the on-set-parameters callback already
// enforces (exclusive ">0" gains are given a 0.0 panel floor; the callback still
// rejects an exact 0). Mirrors avoidance_controller.cpp's kTunables.
struct CrabbingTunable
{
  const char * suffix;
  double default_value;
  double default_min;
  double default_max;
  const char * units;
  const char * group;
  const char * description;
};

constexpr CrabbingTunable kTunables[] = {
  {"heading_rate_gain", 1.0, 0.0, 10.0, "", "heading",
    "Inner heading-loop proportional gain (yaw rate per heading error)."},
  {"max_yaw_rate", M_PI, 0.0, 2.0 * M_PI, "rad/s", "heading",
    "Yaw-rate clamp applied to the heading loop (rad/s)."},
  {"lookahead_distance", 0.0, 0.0, 100.0, "m", "lookahead",
    "Fixed pure-pursuit look-ahead distance (m; 0 = follow the segment azimuth)."},
  {"lookahead_time", 0.0, 0.0, 30.0, "s", "lookahead",
    "Speed-scaled look-ahead horizon (s; 0 = off, use the fixed distance)."},
  {"lookahead_min_distance", 1.0, 0.0, 100.0, "m", "lookahead",
    "Floor for the speed-scaled look-ahead distance (m; applies when time > 0)."},
  {"new_plan_goal_tolerance", 1.0, 0.0, 100.0, "m", "tracking",
    "Goal-pose move that counts as a genuinely new line and resets the cursor (m)."},
  {"cross_track_error_slew_rate", 0.0, 0.0, 50.0, "m/s", "tracking",
    "Cross-track-error slew-rate limit fed to the PID (m/s; 0 = off)."},
  {"pid.gain_ref_speed", 0.0, 0.0, 20.0, "m/s", "pid",
    "Reference speed for the cross-track gain schedule (m/s; 0 = disabled)."},
  {"pid.gain_v_min", 0.5, 0.0, 20.0, "m/s", "pid",
    "Divisor floor for the gain schedule (m/s; the callback enforces > 0)."},
  {"turn_speed_max_crab_deg", 0.0, 0.0, 90.0, "deg", "speed",
    "Crab angle at which turn-speed regulation reaches its floor (deg; 0 = disabled)."},
  {"turn_speed_min_factor", 0.3, 0.0, 1.0, "", "speed",
    "Minimum surge fraction when crabbing hardest (dimensionless; the shared floor for "
    "BOTH turn-speed regulators — the reactive crab-angle one (turn_speed_max_crab_deg) "
    "and the anticipatory curvature one (turn_speed_curvature_min_radius))."},
  {"turn_speed_curvature_min_radius", 0.0, 0.0, 200.0, "m", "speed",
    "Path radius of curvature below which the boat slows anticipating a turn (m; 0 = disabled)."},
  // Default 0 (the zero command past the end, no behaviour change) until
  // unh_marine_navigation#122 (who decides a line is finished) is decided; the
  // field value is 0.5.
  {"past_end_speed_factor", 0.0, 0.0, 1.0, "", "speed",
    "Past the end of the path with the goal not reached, steer back to the final pose at "
    "this fraction of the path speed when pointing at it (dimensionless; 0, the default, = "
    "command zero, the behaviour before 2026-10-22; field value 0.5)."},
  {"past_end_min_speed_factor", 0.25, 0.0, 1.0, "", "speed",
    "Past the end of the path, the fraction of the path speed with the final pose abeam or "
    "behind, so the boat slows to turn back (dimensionless, > 0; capped at "
    "past_end_speed_factor)."},
};

// default_speed's panel range. Permissive enough that every physically
// meaningful survey-USV speed is in range (so the bespoke configure-time
// fallback, not the descriptor, handles invalid values); only a
// self-contradictory out-of-range override fails loudly at declare. Matches the
// avoidance sibling's avoid_speed bound (0..20 m/s).
constexpr double kDefaultSpeedMin = 0.0;
constexpr double kDefaultSpeedMax = 20.0;

// The stall-monitor tunables (stall_monitor.hpp), declared by
// declareCrabbingStallParams and validated by configure()'s read_validated and
// the on-set-parameters callback with the same bounds (exclusive_lo:
// "> min" instead of ">= min"; max inclusive). The [min, max] band is also
// the descriptor range on Jazzy.
// Not bound to the marine_control panel. stall.enabled (bool) is separate.
struct StallTunable
{
  const char * suffix;
  double default_value;
  double min;
  double max;
  bool exclusive_lo;
  const char * description;
};

constexpr StallTunable kStallTunables[] = {
  {"stall.progress_window_s", 30.0, 0.0, 3600.0, true,
    "Stall rule 1: the distance to go must drop by stall.min_progress_m within this "
    "window (s)."},
  {"stall.min_progress_m", 10.0, 0.0, 1000.0, true,
    "Stall rule 1: required drop of the distance to go per window (m; half of what is "
    "left counts when less than twice this remains)."},
  {"stall.zero_command_timeout_s", 5.0, 0.0, 600.0, true,
    "Stall rule 2: a zero command with the goal not reached for this long is a stall (s)."},
  {"stall.min_command_speed", 0.05, 0.0, 5.0, false,
    "Stall rule 2: a commanded planar speed at or below this counts as zero (m/s)."},
  {"stall.max_avoid_hold_s", 120.0, 0.0, 3600.0, true,
    "Stall rule 3: an avoidance hold pauses rules 1 and 2 for at most this long since "
    "the last progress (s)."},
  {"stall.at_goal_timeout_s", 30.0, 0.0, 3600.0, true,
    "Inside the goal checker's xy tolerance the rules pause for at most this long (s)."},
  {"stall.restart_gap_s", 2.0, 0.0, 600.0, true,
    "A gap between control cycles longer than this restarts the monitor (a new or "
    "resumed goal) and clears a latched verdict (s)."},
};
}  // namespace

void declareCrabbingDefaultSpeed(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  rcl_interfaces::msg::FloatingPointRange fp_range;
  fp_range.from_value = kDefaultSpeedMin;
  fp_range.to_value = kDefaultSpeedMax;
  fp_range.step = 0.0;  // continuous
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description =
    "Commanded survey speed (m/s). Live-tunable from the operator station and via "
    "ros2 param set; both land on the same atomic.";
  descriptor.floating_point_range.push_back(fp_range);
  // Default 1.0 is within range, so a deployment that does not override it never
  // throws. An out-of-range *override* fails loudly here; every in-range value
  // (including 0 and the wrong-type/integer cases) still flows to the bespoke
  // fallback in configure().
  nav2_compat::declare_parameter_if_not_declared(
    node, name + ".default_speed", rclcpp::ParameterValue(1.0), descriptor);
}

void declareCrabbingControlParams(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  for (const auto & t : kTunables) {
    const std::string base = name + "." + t.suffix;

    // Startup-only bound parameter: [min, max] for the FloatingPointRange.
    // Platforms override it per deployment; a malformed value (wrong size/type,
    // non-finite, or min >= max) is rejected with a warning and the built-in
    // default range is used instead. Declared dynamic_typing so a platform may
    // write the bounds as an integer array (`[1, 10]`, the natural YAML form)
    // without a type-mismatch throw at declare; integer arrays are coerced below.
    rcl_interfaces::msg::ParameterDescriptor range_desc;
    range_desc.dynamic_typing = true;
    nav2_compat::declare_parameter_if_not_declared(
      node, base + "_range",
      rclcpp::ParameterValue(std::vector<double>{t.default_min, t.default_max}), range_desc);

    std::vector<double> range;
    const auto range_value = node->get_parameter(base + "_range").get_parameter_value();
    if (range_value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      range = range_value.get<std::vector<double>>();
    } else if (range_value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
      const auto ints = range_value.get<std::vector<int64_t>>();
      range.assign(ints.begin(), ints.end());
    }  // any other type leaves `range` empty -> malformed fallback below

    double rmin = t.default_min;
    double rmax = t.default_max;
    // A well-formed override is two finite, ordered bounds whose lower bound is
    // not below this tunable's valid floor (t.default_min). The floor mirrors
    // the on-set-parameters callback's positivity/validity rule (see the
    // kTunables comment): a negative-but-ordered range such as [-5, -1] is
    // ordered yet advertises a band the callback rejects wholesale (every value
    // < 0, and exactly 0 for the exclusive ">0" gains), leaving the advertised
    // range inconsistent with anything that can actually be set. Treat such a
    // range as malformed and fall back to the built-in default, same as a
    // misordered or non-finite one.
    //
    // Ceiling: most tunables have NO callback-enforced upper bound, so the
    // advertised ceiling (the FloatingPointRange's to_value, which rclcpp uses
    // as the settable cap) is itself what a platform tunes — widening above
    // default_max is legitimate. The one exception is turn_speed_min_factor,
    // whose on-set callback hard-rejects `v > 1.0` (it is a surge fraction).
    // Advertising a ceiling above 1.0 there would offer the panel a band the
    // callback rejects wholesale, the same inconsistency the floor guard blocks,
    // so require its override ceiling to stay within default_max (== 1.0).
    const std::string suffix(t.suffix);
    const bool has_callback_hard_max = suffix == "turn_speed_min_factor" ||
      suffix == "past_end_speed_factor" || suffix == "past_end_min_speed_factor";
    const bool ceiling_ok = !has_callback_hard_max || range.size() != 2 ||
      range[1] <= t.default_max;
    // past_end_speed_factor is an off switch whose default 0 is "off": a floor
    // above 0 would clamp that default up (steering on without the factor
    // being set) and make it impossible to switch off live. Its override may
    // narrow the ceiling, but its floor must stay 0; any other floor is
    // rejected like a malformed range.
    const bool floor_pinned_to_zero = suffix == "past_end_speed_factor";
    const bool floor_ok = !floor_pinned_to_zero || range.size() != 2 ||
      !(range[0] > t.default_min);
    if (range.size() == 2 && std::isfinite(range[0]) && std::isfinite(range[1]) &&
      range[0] < range[1] && range[0] >= t.default_min && ceiling_ok && floor_ok)
    {
      rmin = range[0];
      rmax = range[1];
    } else if (!floor_ok) {
      RCLCPP_ERROR(
        node->get_logger(),
        "%s: '%s_range' floor %g is above 0; the floor must stay 0 so the factor can "
        "always be set to 0 (past-end steering off, the default). Using default [%g, %g].",
        name.c_str(), t.suffix, range[0], t.default_min, t.default_max);
    } else {
      RCLCPP_WARN(
        node->get_logger(),
        "%s: malformed '%s_range' (need [min, max] with %g <= min < max%s); using "
        "default [%g, %g].", name.c_str(), t.suffix, t.default_min,
        has_callback_hard_max ? " and max <= 1.0" : "",
        t.default_min, t.default_max);
    }

    rcl_interfaces::msg::FloatingPointRange fp_range;
    fp_range.from_value = rmin;
    fp_range.to_value = rmax;
    fp_range.step = 0.0;  // continuous
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = t.description;
    descriptor.floating_point_range.push_back(fp_range);

    // Clamp the built-in default into the (possibly platform-narrowed) range so
    // declaring it never trips rclcpp's initial-value range validation. A
    // platform that overrides the *value* out of its own range fails loudly at
    // declare time, which is the correct signal for a self-contradictory config.
    const double initial = std::clamp(t.default_value, rmin, rmax);
    nav2_compat::declare_parameter_if_not_declared(
      node, base, rclcpp::ParameterValue(initial), descriptor);
  }
}

void bindCrabbingControls(marine_control::ControlServer & server, const std::string & name)
{
  server.bind_parameter(name + ".default_speed", "m/s", "speed");
  for (const auto & t : kTunables) {
    server.bind_parameter(name + "." + t.suffix, t.units, t.group);
  }
}

void declareCrabbingStallParams(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor enabled_desc;
  enabled_desc.description =
    "Stall detection master switch: throw nav2_core::FailedToMakeProgress when the "
    "follower stops making progress (rules in stall_monitor.hpp). Off by default until "
    "the design question of who decides a line is finished "
    "(unh_marine_navigation#122) is settled; set true to use the stall.* rules.";
  nav2_compat::declare_parameter_if_not_declared(
    node, name + ".stall.enabled", rclcpp::ParameterValue(false), enabled_desc);

  for (const auto & t : kStallTunables) {
    rcl_interfaces::msg::FloatingPointRange fp_range;
    fp_range.from_value = t.min;
    fp_range.to_value = t.max;
    fp_range.step = 0.0;  // continuous
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = t.description;
#if MARINE_NAV_NAV2_AFTER_JAZZY
    // rclcpp after Jazzy rejects any non-double value of a parameter that has
    // a floating_point_range, dynamic typing or not, so the range would refuse
    // the integer values dynamic typing is here to accept. No range in the
    // descriptor; read_validated and the callback enforce [min, max].
    (void)fp_range;
#else
    descriptor.floating_point_range.push_back(fp_range);
#endif
    // Dynamic typing: `stall.progress_window_s: 30` in YAML parses as an
    // integer, which a statically double-typed declare would reject with an
    // InvalidParameterTypeException, failing controller_server bring-up. It is
    // coerced by read_validated / the callback instead. rclcpp range-checks
    // only doubles against floating_point_range, so the callback's bound
    // checks are what guard an integer.
    descriptor.dynamic_typing = true;
    nav2_compat::declare_parameter_if_not_declared(
      node, name + "." + t.suffix, rclcpp::ParameterValue(t.default_value), descriptor);
  }
}

void CrabbingPathFollower::configure(
  const nav2_compat::PluginNode::WeakPtr & parent,
  std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;

  auto node = node_.lock();

  costmap_ros_ = costmap_ros;
  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  pid_ = std::make_shared<control_toolbox::PidROS>(node, plugin_name_+".pid", plugin_name_+"/pid");
  control_toolbox::AntiWindupStrategy pid_anti_windup_strategy;
  pid_anti_windup_strategy.set_type("conditional_integration");
  pid_anti_windup_strategy.i_max = 75.0;
  pid_anti_windup_strategy.i_min = -75.0;
  pid_->initialize_from_args(1.0, 0.0, 0.0, 90.0, -90.0, pid_anti_windup_strategy, false);

  nav2_compat::declare_parameter_if_not_declared(node, plugin_name_ + ".pid.reset_threshold_seconds", rclcpp::ParameterValue(1.0));
  double pid_reset_threshold_seconds = node->get_parameter(plugin_name_ + ".pid.reset_threshold_seconds").as_double();
  pid_reset_threshold_ = rclcpp::Duration::from_seconds(pid_reset_threshold_seconds);

  // Declare default_speed with its marine_control FloatingPointRange descriptor
  // (the panel binds to it). The bespoke type/finite/>0 fallback immediately
  // below is unchanged: the [0, 20] range is permissive enough that every
  // physically meaningful value still routes through that fallback.
  declareCrabbingDefaultSpeed(node, plugin_name_);
  // Apply the same type + isfinite + >0 guard at configure-time that the
  // param callback below applies to live updates. Without this, an
  // invalid YAML/launch value (wrong type, NaN/Inf, <=0) propagates into
  // computeVelocityCommands before any SetParameters update can correct it.
  // The wrong-type case is real: `default_speed: 1` in YAML parses as
  // integer (PARAMETER_INTEGER), and a bare `as_double()` then throws
  // InvalidParameterTypeException — which would abort configure() instead
  // of falling back, defeating the safety guard.
  {
    const std::string default_speed_param = plugin_name_ + ".default_speed";
    const auto initial_param = node->get_parameter(default_speed_param);
    // Accept both PARAMETER_DOUBLE and PARAMETER_INTEGER. YAML `default_speed: 2`
    // (no decimal) parses as integer — a common operator mistake worth
    // coercing rather than silently rejecting. Other types route through
    // the invalid branch below.
    double initial_value;
    bool type_ok = true;
    const auto initial_type = initial_param.get_type();
    if (initial_type == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      initial_value = initial_param.as_double();
    } else if (initial_type == rclcpp::ParameterType::PARAMETER_INTEGER) {
      initial_value = static_cast<double>(initial_param.as_int());
    } else {
      initial_value = std::numeric_limits<double>::quiet_NaN();
      type_ok = false;
    }
    if (type_ok && std::isfinite(initial_value) && initial_value > 0.0) {
      desired_speed_.store(initial_value);
    } else {
      constexpr double kFallback = 1.0;
      // Use value_to_string() so the WARN shows the actual provided value
      // (e.g. "false", "[1, 2]") rather than the nan placeholder we use
      // internally to route wrong-type cases through the invalid branch.
      RCLCPP_WARN(
        logger_,
        "CrabbingPathFollower: configured default_speed is invalid "
        "(type=%s, value=%s; must be a finite positive number); "
        "falling back to %.3f m/s",
        rclcpp::to_string(initial_type).c_str(),
        initial_param.value_to_string().c_str(), kFallback);
      desired_speed_.store(kFallback);
      // Write the fallback back to the parameter so the param service reports
      // the effective value. Without this, `ros2 param get` would keep showing
      // the original invalid value while the controller runs at the fallback,
      // which is misleading at field-debug time. The on-set-parameters
      // callback isn't registered yet at this point in configure(), so this
      // doesn't re-trigger validation. Wrapped in try/catch defensively —
      // set_parameter can throw if the node is being torn down concurrently.
      try {
        node->set_parameter(rclcpp::Parameter(default_speed_param, kFallback));
      } catch (const std::exception & e) {
        // Broad catch: covers all rclcpp::exceptions::* (e.g., RCLError,
        // InvalidParameterValueException from a future param validator) plus
        // any std-derived exception. Narrower catches risk propagating out of
        // configure() and failing controller bring-up on the very edge case
        // the fallback is trying to defend against.
        RCLCPP_WARN(
          logger_,
          "CrabbingPathFollower: could not update default_speed parameter to "
          "fallback %.3f (param service refused): %s",
          kFallback, e.what());
      }
    }
  }

  // Live updates: a SetParameters call against this node (from `ros2 param set`
  // or a BT plugin per task) will update `desired_speed_` in place. Other
  // parameters are passed through unchanged. Only logs when the value
  // actually changes to avoid log spam if some caller pushes the same
  // value repeatedly.
  const std::string default_speed_name = plugin_name_ + ".default_speed";
  params_cb_handle_ = node->add_on_set_parameters_callback(
    [this, default_speed_name](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;

      // Coerce a numeric (double or integer) parameter; sets result.reason and
      // returns false for a non-numeric type.
      auto as_number = [&result](const rclcpp::Parameter & p, double & out) -> bool {
        const auto t = p.get_type();
        if (t == rclcpp::ParameterType::PARAMETER_DOUBLE) {out = p.as_double(); return true;}
        if (t == rclcpp::ParameterType::PARAMETER_INTEGER) {
          out = static_cast<double>(p.as_int());
          return true;
        }
        result.successful = false;
        result.reason = p.get_name() +
          " must be numeric (double or integer); got '" + p.value_to_string() + "'";
        return false;
      };
      // Validate (finite + lower bound) and live-update one tuning atomic.
      auto update = [this, &result](
          std::atomic<double> & target, double v, double lo, bool exclusive_lo,
          const char * pn) -> bool {
        if (!(std::isfinite(v) && (exclusive_lo ? v > lo : v >= lo))) {
          result.successful = false;
          result.reason = std::string(pn) + " must be finite and " +
            (exclusive_lo ? "> " : ">= ") + std::to_string(lo) + "; got " + std::to_string(v);
          return false;
        }
        const double prev = target.load();
        if (v != prev) {
          target.store(v);
          RCLCPP_INFO(logger_, "CrabbingPathFollower: %s updated %.3f -> %.3f", pn, prev, v);
        }
        return true;
      };
      const std::string base = plugin_name_;
      const std::string past_end_speed_name = base + ".past_end_speed_factor";
      const std::string past_end_min_speed_name = base + ".past_end_min_speed_factor";
      for (const auto & p : params) {
        const std::string & name = p.get_name();
        if (name == default_speed_name) {
        // Accept PARAMETER_DOUBLE and PARAMETER_INTEGER (CLI `ros2 param set
        // ... 2` parses as integer; common operator mistake worth coercing).
        // Reject other types explicitly so callers see the error instead of
        // a silent state mismatch between param service and controller.
        // Mirrors the configure-time type check above.
        double new_value;
        const auto p_type = p.get_type();
        if (p_type == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          new_value = p.as_double();
        } else if (p_type == rclcpp::ParameterType::PARAMETER_INTEGER) {
          new_value = static_cast<double>(p.as_int());
        } else {
          result.successful = false;
          result.reason =
            "default_speed must be a numeric type (double or integer); got type='" +
            rclcpp::to_string(p_type) + "', value='" +
            p.value_to_string() + "'";
          return result;
        }
        // Reject non-finite or non-positive speeds at the parameter boundary.
        // Without this guard NaN/Inf propagates into desired_speed_ and then
        // into computeVelocityCommands' target_speed, commanding NaN cmd_vel
        // on an autonomous boat. The BT-side SetControllerSpeed plugin has
        // its own isfinite check; this is defense in depth (operators may
        // also `ros2 param set` directly).
        if (!std::isfinite(new_value) || new_value <= 0.0) {
          result.successful = false;
          result.reason =
            "default_speed must be a finite positive value (m/s); got " +
            std::to_string(new_value);
          // Don't update desired_speed_; the operator's request is rejected
          // and the controller stays at its prior value.
          return result;
        }
        const double prev_value = desired_speed_.load();
        if (new_value != prev_value) {
          desired_speed_.store(new_value);
          RCLCPP_INFO(
            logger_,
            "CrabbingPathFollower: default_speed updated %.3f -> %.3f m/s",
            prev_value, new_value);
        }
        } else if (name == base + ".heading_rate_gain") {
          double v;
          if (!as_number(p, v) || !update(heading_rate_gain_, v, 0.0, true, "heading_rate_gain")) {
            return result;
          }
        } else if (name == base + ".max_yaw_rate") {
          double v;
          if (!as_number(p, v) || !update(max_yaw_rate_, v, 0.0, true, "max_yaw_rate")) {
            return result;
          }
        } else if (name == base + ".lookahead_distance") {
          double v;
          if (!as_number(p, v) ||
            !update(lookahead_distance_, v, 0.0, false, "lookahead_distance"))
          {
            return result;
          }
        } else if (name == base + ".lookahead_time") {
          double v;
          if (!as_number(p, v) || !update(lookahead_time_, v, 0.0, false, "lookahead_time")) {
            return result;
          }
        } else if (name == base + ".lookahead_min_distance") {
          double v;
          if (!as_number(p, v) ||
            !update(lookahead_min_distance_, v, 0.0, false, "lookahead_min_distance"))
          {
            return result;
          }
        } else if (name == base + ".new_plan_goal_tolerance") {
          double v;
          if (!as_number(p, v) ||
            !update(new_plan_goal_tolerance_, v, 0.0, false, "new_plan_goal_tolerance"))
          {
            return result;
          }
        } else if (name == base + ".cross_track_error_slew_rate") {
          double v;
          if (!as_number(p, v) ||
            !update(cross_track_error_slew_rate_, v, 0.0, false, "cross_track_error_slew_rate"))
          {
            return result;
          }
        } else if (name == base + ".pid.gain_ref_speed") {
          // >= 0: 0.0 disables the gain schedule (the default), so it is valid.
          double v;
          if (!as_number(p, v) ||
            !update(pid_gain_ref_speed_, v, 0.0, false, "pid.gain_ref_speed"))
          {
            return result;
          }
        } else if (name == base + ".pid.gain_v_min") {
          // > 0 (exclusive): the divisor floor must stay strictly positive so the
          // gain schedule can never divide by zero / blow up at creep.
          double v;
          if (!as_number(p, v) ||
            !update(pid_gain_v_min_, v, 0.0, true, "pid.gain_v_min"))
          {
            return result;
          }
        } else if (name == base + ".turn_speed_max_crab_deg") {
          // >= 0: 0.0 disables turn-speed regulation (the default), so it is valid.
          double v;
          if (!as_number(p, v) ||
            !update(turn_speed_max_crab_deg_, v, 0.0, false, "turn_speed_max_crab_deg"))
          {
            return result;
          }
        } else if (name == base + ".turn_speed_min_factor") {
          // In [0, 1]: it is a surge fraction. The generic update() enforces only
          // the >= 0 lower bound, so reject v > 1.0 explicitly here — BEFORE
          // update() runs — so an out-of-range value is never committed to the
          // atomic before the rejection returns.
          double v;
          if (!as_number(p, v)) {
            return result;
          }
          if (v > 1.0) {
            result.successful = false;
            result.reason =
              "turn_speed_min_factor must be <= 1.0 (a surge fraction); got " +
              std::to_string(v);
            return result;
          }
          if (!update(turn_speed_min_factor_, v, 0.0, false, "turn_speed_min_factor")) {
            return result;
          }
        } else if (name == base + ".turn_speed_curvature_min_radius") {
          // >= 0: 0.0 disables anticipatory curvature regulation (the default),
          // so it is valid. No upper bound in the callback — a platform tunes the
          // engagement radius freely (the panel range caps it at 200 m).
          double v;
          if (!as_number(p, v) ||
            !update(
              turn_speed_curvature_min_radius_, v, 0.0, false,
              "turn_speed_curvature_min_radius"))
          {
            return result;
          }
        } else if (name == past_end_speed_name || name == past_end_min_speed_name) {
          // Surge fractions. past_end_speed_factor is in [0, 1] (0 = the zero
          // command past the end); past_end_min_speed_factor is in (0, 1] (a
          // zero floor would command zero while the boat turns back, which the
          // stall monitor's rule 2 reads as a stall). The upper bound is checked
          // BEFORE update() so a rejected value is never committed.
          const bool is_min = name == past_end_min_speed_name;
          const char * pn = is_min ? "past_end_min_speed_factor" : "past_end_speed_factor";
          double v;
          if (!as_number(p, v)) {
            return result;
          }
          if (v > 1.0) {
            result.successful = false;
            result.reason = std::string(pn) + " must be <= 1.0 (a surge fraction); got " +
            std::to_string(v);
            return result;
          }
          if (!update(
              is_min ? past_end_min_speed_factor_ : past_end_speed_factor_, v, 0.0, is_min, pn))
          {
            return result;
          }
        } else if (name == base + ".stall.enabled") {
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
            result.successful = false;
            result.reason = "stall.enabled must be a bool; got '" + p.value_to_string() + "'";
            return result;
          }
          const bool prev = stall_enabled_.load();
          if (p.as_bool() != prev) {
            stall_enabled_.store(p.as_bool());
            RCLCPP_INFO(
              logger_, "CrabbingPathFollower: stall.enabled updated %s -> %s",
              prev ? "true" : "false", p.as_bool() ? "true" : "false");
          }
        } else if (name.rfind(base + ".stall.", 0) == 0) {
          std::atomic<double> * target = stallTarget(name.substr(base.size() + 1));
          if (target != nullptr) {
            const std::string suffix = name.substr(base.size() + 1);
            bool exclusive_lo = true;
            double hi = std::numeric_limits<double>::infinity();
            for (const auto & t : kStallTunables) {
              if (suffix == t.suffix) {
                exclusive_lo = t.exclusive_lo;
                hi = t.max;
              }
            }
            double v;
            if (!as_number(p, v)) {
              return result;
            }
            // The descriptor's upper bound, checked here too: rclcpp does not
            // range-check an integer, and has no range to check after Jazzy.
            if (v > hi) {
              result.successful = false;
              result.reason = suffix + " must be <= " + std::to_string(hi) + "; got " +
                std::to_string(v);
              return result;
            }
            if (!update(*target, v, 0.0, exclusive_lo, suffix.c_str())) {
              return result;
            }
          }
        }
      }
      return result;
    });

  nav2_compat::declare_parameter_if_not_declared(node, plugin_name_ + ".visualization", rclcpp::ParameterValue(visualize_));
  visualize_ = node->get_parameter(plugin_name_ + ".visualization").as_bool();
  if(visualize_)
  {
    visualization_publisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "path_follower_visualization", 1);
  }

  nav2_compat::declare_parameter_if_not_declared(node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(transform_tolerance_));
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance_);

  // Declare the fourteen live operator-tunables with FloatingPointRange descriptors
  // (and their `<name>.<tunable>_range` startup overrides) BEFORE the
  // read_validated block below, so the descriptor attaches at first declaration;
  // read_validated's declare_parameter_if_not_declared then no-ops the
  // declaration but still reads + validates the value into the atomic. This is
  // also what the marine_control panel binds to. (default_speed was declared
  // with its own descriptor above.)
  declareCrabbingControlParams(node, plugin_name_);

  // Inner heading loop + pure-pursuit look-ahead (see header). All defaults
  // reproduce the historical segment-azimuth behaviour, so nothing changes
  // until tuned. Declared + validated here, kept live-tunable by the parameter
  // callback below (same finite/lower-bound validation). exclusive_lo gates
  // ">lo" (gains, max_yaw_rate) vs ">=lo" (look-ahead distances / tolerance).
  auto read_validated = [&](const std::string & suffix, std::atomic<double> & target,
      double lo, bool exclusive_lo, double hi = std::numeric_limits<double>::infinity()) {
      double v = target.load();
      const std::string pname = plugin_name_ + suffix;
      nav2_compat::declare_parameter_if_not_declared(node, pname, rclcpp::ParameterValue(v));
      // Read generically and coerce integer -> double so `max_yaw_rate: 1` in
      // YAML (parsed as an integer) doesn't throw InvalidParameterTypeException
      // — the same operator footgun handled for default_speed above.
      const rclcpp::Parameter param = node->get_parameter(pname);
      const auto ptype = param.get_type();
      if (ptype == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        v = param.as_double();
      } else if (ptype == rclcpp::ParameterType::PARAMETER_INTEGER) {
        v = static_cast<double>(param.as_int());
      } else {
        RCLCPP_WARN(
          logger_, "CrabbingPathFollower: %s has non-numeric type; keeping %.3f",
          pname.c_str(), target.load());
        return;
      }
      if (std::isfinite(v) && (exclusive_lo ? v > lo : v >= lo) && v <= hi) {
        target.store(v);
      } else {
        RCLCPP_WARN(
          logger_, "CrabbingPathFollower: %s=%.3f invalid; keeping %.3f",
          pname.c_str(), v, target.load());
      }
    };
  read_validated(".heading_rate_gain", heading_rate_gain_, 0.0, true);
  read_validated(".max_yaw_rate", max_yaw_rate_, 0.0, true);
  read_validated(".lookahead_distance", lookahead_distance_, 0.0, false);
  read_validated(".lookahead_time", lookahead_time_, 0.0, false);
  read_validated(".lookahead_min_distance", lookahead_min_distance_, 0.0, false);
  read_validated(".new_plan_goal_tolerance", new_plan_goal_tolerance_, 0.0, false);
  read_validated(".cross_track_error_slew_rate", cross_track_error_slew_rate_, 0.0, false);
  // Cross-track gain schedule (#76). gain_ref_speed >= 0 (0 = disabled, the
  // default); gain_v_min > 0 (the divisor floor must stay strictly positive).
  // Sub-namespaced under .pid. to sit alongside .pid.reset_threshold_seconds.
  read_validated(".pid.gain_ref_speed", pid_gain_ref_speed_, 0.0, false);
  read_validated(".pid.gain_v_min", pid_gain_v_min_, 0.0, true);
  // Turn-speed regulation (#87). max_crab_deg >= 0 (0 = disabled, the default);
  // min_factor >= 0 — its [0, 1] upper bound is enforced by the FloatingPointRange
  // descriptor declared in declareCrabbingControlParams (a YAML override > 1 fails
  // loudly at declare) and by the on-set-parameters callback for live updates.
  read_validated(".turn_speed_max_crab_deg", turn_speed_max_crab_deg_, 0.0, false);
  read_validated(".turn_speed_min_factor", turn_speed_min_factor_, 0.0, false);
  // Anticipatory curvature regulation (#89). min_radius >= 0 (0 = disabled, the
  // default). No upper bound here — a platform tunes the engagement radius
  // freely; the FloatingPointRange descriptor advertises a [0, 200] m panel band.
  read_validated(
    ".turn_speed_curvature_min_radius", turn_speed_curvature_min_radius_, 0.0, false);
  // Past the end of the path. speed_factor >= 0 (0 = the zero command),
  // min_speed_factor > 0; the [0, 1] upper bounds are enforced by the
  // FloatingPointRange descriptors (a YAML override > 1 fails loudly at declare)
  // and by the on-set-parameters callback for live updates.
  read_validated(".past_end_speed_factor", past_end_speed_factor_, 0.0, false);
  read_validated(".past_end_min_speed_factor", past_end_min_speed_factor_, 0.0, true);

  // Stall detection (stall_monitor.hpp). Declared with range descriptors, then
  // read + validated like the tunables above (an invalid value keeps the
  // default, warned).
  declareCrabbingStallParams(node, plugin_name_);
  for (const auto & t : kStallTunables) {
    std::atomic<double> * target = stallTarget(t.suffix);
    if (target != nullptr) {
      read_validated(std::string(".") + t.suffix, *target, 0.0, t.exclusive_lo, t.max);
    }
  }
  {
    const rclcpp::Parameter enabled = node->get_parameter(plugin_name_ + ".stall.enabled");
    if (enabled.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      stall_enabled_.store(enabled.as_bool());
    } else {
      RCLCPP_WARN(
        logger_, "CrabbingPathFollower: %s.stall.enabled is not a bool (%s); keeping false",
        plugin_name_.c_str(), enabled.value_to_string().c_str());
      stall_enabled_.store(false);
    }
  }
  stall_monitor_.reset();

  // marine_control panel namespace for the control topics created in activate().
  // Defaults to plugin_name_, so a standalone controller's topics are
  // byte-identical to before this change (~/control/<plugin_name_>/state|change).
  // A controller wrapped under the SAME plugin name (marine_nav_avoidance_controller
  // configures + activates its inner controller as plugin_name_, and itself
  // advertises a ControlServer on ~/control/<plugin_name_>/...) sets this to a
  // distinct value in its deployment config so the inner and wrapping servers
  // don't collide on identical topics. The bound parameter NAMES stay
  // <plugin_name_>.* regardless — only the panel channel is namespaced.
  rcl_interfaces::msg::ParameterDescriptor ns_desc;
  ns_desc.description =
    "marine_control panel namespace for this controller's control topics "
    "(~/control/<namespace>/state|change). Defaults to the plugin name; set to a "
    "distinct value when this follower is wrapped (e.g. by the avoidance controller) "
    "so the inner and wrapping ControlServers do not collide on identical topics.";
  nav2_compat::declare_parameter_if_not_declared(
    node, plugin_name_ + ".marine_control.namespace",
    rclcpp::ParameterValue(plugin_name_), ns_desc);
  marine_control_namespace_ =
    node->get_parameter(plugin_name_ + ".marine_control.namespace").as_string();
  if (marine_control_namespace_.empty()) {
    marine_control_namespace_ = plugin_name_;  // empty -> standalone layout
  }

  global_pub_ = node->create_publisher<nav_msgs::msg::Path>("received_global_plan", 1);
}

void CrabbingPathFollower::cleanup()
{
  // Release the parameter callback registered in configure() so rclcpp's
  // callback list no longer holds a lambda capturing `this`. Pairs with
  // the registration above; without it the callback would only release
  // at destructor time, which is fine in well-ordered teardown but
  // leaves a small lifecycle window where a parameter SetParameters
  // could trigger the callback against a plugin in the wrong lifecycle
  // state. Aligns with the nav2 controller plugin idiom of mirroring
  // configure()'s resource acquisition in cleanup().
  params_cb_handle_.reset();
  // Safety net: nav2 can call cleanup() without a prior deactivate(); tear down
  // the marine_control server here too (mirrors avoidance_controller cleanup()).
  control_server_.reset();
  RCLCPP_INFO(logger_, "Cleaning up controller plugin %s", plugin_name_.c_str());
}


void CrabbingPathFollower::activate()
{
  stall_monitor_.reset();
  avoiding_ = false;
  past_end_active_ = false;
  global_pub_->on_activate();
  if (visualize_)
  {
    visualization_publisher_->on_activate();
  }
  pid_->initialize_from_ros_parameters();

  // Expose the live tunables on the marine_control panel while the controller is
  // active (reset in deactivate/cleanup). The server attaches to the parent
  // controller_server node. Dual-path invariant: an operator change arriving as
  // a marine_control `change` message is applied by setting the bound parameter,
  // which runs the SAME add_on_set_parameters_callback registered in configure()
  // — so a panel change and a `ros2 param set` both land on the same std::atomic
  // members and stay consistent. No second callback is needed.
  //
  // bind runs here, before any server callback can dispatch: the
  // controller_server is single-threaded (nav2 default), so activate() owns the
  // executor thread for the duration of this call, satisfying control_server.hpp's
  // bind-before-spin contract. Composing the controller_server into a
  // multi-threaded executor would void that — don't, without revisiting it.
  //
  // The topic namespace is marine_control_namespace_ (defaults to plugin_name_,
  // reproducing the standalone layout; differentiated when wrapped — see
  // configure()), so a wrapped follower and its wrapper never advertise on the
  // same ~/control/<ns>/state|change topics.
  if (auto node = node_.lock()) {
    marine_control::ControlServerOptions options;
    options.device_name = "Crabbing Path Follower (" + plugin_name_ + ")";
    options.state_topic = "~/control/" + marine_control_namespace_ + "/state";
    options.change_topic = "~/control/" + marine_control_namespace_ + "/change";
    control_server_ = std::make_shared<marine_control::ControlServer>(node.get(), options);
    bindCrabbingControls(*control_server_, plugin_name_);
    // Surface the resolved namespace + topics so a deployment that wrapped this
    // follower but forgot to set `<plugin_name_>.marine_control.namespace` to a
    // distinct value is diagnosable from the logs (the collision would
    // otherwise only show up by inspecting the live topic graph). When unset
    // the namespace is plugin_name_, so this also documents the standalone
    // layout. This is the practical mitigation for the config-not-enforced wrap
    // case (the inner + wrapping ControlServers share topics only if both
    // resolve to the same namespace).
    RCLCPP_INFO(
      logger_,
      "CrabbingPathFollower: marine_control namespace '%s' -> topics "
      "~/control/%s/state and ~/control/%s/change",
      marine_control_namespace_.c_str(), marine_control_namespace_.c_str(),
      marine_control_namespace_.c_str());
  } else {
    // The weak parent-node pointer failed to lock — we can't create the
    // ControlServer, so the marine_control panel wiring is silently skipped.
    // Warn (via logger_, which is a stored rclcpp::Logger and needs no locked
    // node) so a field operator sees that the tunables won't appear on the
    // operator station; the controller itself still runs on its in-process
    // atomics. Control flow is unchanged — this only makes the skip observable.
    RCLCPP_WARN(
      logger_,
      "CrabbingPathFollower: parent node expired during activate() of plugin "
      "%s; skipping marine_control panel wiring (no ControlServer created). "
      "Tunables remain live in-process but will not be exposed topside.",
      plugin_name_.c_str());
  }

  RCLCPP_INFO(logger_, "Activating controller plugin %s", plugin_name_.c_str());
}

void CrabbingPathFollower::deactivate()
{
  // Tear down the control channel so the panel stops advertising for an inactive
  // controller (heartbeat/change sub gone before re-activation).
  control_server_.reset();
  stall_monitor_.reset();
  avoiding_ = false;
  RCLCPP_INFO(logger_, "Deactivating controller plugin %s", plugin_name_.c_str());
}

void CrabbingPathFollower::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  speed_limit_ = speed_limit;
  speed_limit_is_percentage_ = percentage;
}

void CrabbingPathFollower::setAvoiding(bool avoiding)
{
  avoiding_ = avoiding;
}

std::atomic<double> * CrabbingPathFollower::stallTarget(const std::string & suffix)
{
  if (suffix == "stall.progress_window_s") {return &stall_progress_window_s_;}
  if (suffix == "stall.min_progress_m") {return &stall_min_progress_m_;}
  if (suffix == "stall.zero_command_timeout_s") {return &stall_zero_command_timeout_s_;}
  if (suffix == "stall.min_command_speed") {return &stall_min_command_speed_;}
  if (suffix == "stall.max_avoid_hold_s") {return &stall_max_avoid_hold_s_;}
  if (suffix == "stall.at_goal_timeout_s") {return &stall_at_goal_timeout_s_;}
  if (suffix == "stall.restart_gap_s") {return &stall_restart_gap_s_;}
  return nullptr;
}

StallConfig CrabbingPathFollower::stallConfig() const
{
  StallConfig config;
  config.enabled = stall_enabled_.load();
  config.progress_window_s = stall_progress_window_s_.load();
  config.min_progress_m = stall_min_progress_m_.load();
  config.zero_command_timeout_s = stall_zero_command_timeout_s_.load();
  config.min_command_speed = stall_min_command_speed_.load();
  config.max_avoid_hold_s = stall_max_avoid_hold_s_.load();
  config.at_goal_timeout_s = stall_at_goal_timeout_s_.load();
  config.restart_gap_s = stall_restart_gap_s_.load();
  return config;
}

void CrabbingPathFollower::checkStall(
  const geometry_msgs::msg::TwistStamped & cmd_vel, nav2_core::GoalChecker * goal_checker)
{
  StallConfig config = stallConfig();
  config.enabled = cycle_stall_enabled_;
  if (!config.enabled) {
    // Off: hold the monitor cleared, as StallMonitor::update would, without
    // querying the goal checker.
    stall_monitor_.reset();
    return;
  }

  // At goal: a geometric test against the final plan pose with the goal
  // checker's xy tolerance. Deliberately NOT goal_checker->isGoalReached():
  // nav2_controller::SimpleGoalChecker is stateful (with `stateful: true`, the
  // default, it stops re-checking xy once xy has been reached), so an extra
  // call from here would change the controller_server's own goal decision.
  // getTolerances() is a pure query of the configured tolerance.
  bool at_goal = false;
  if (goal_checker != nullptr && cycle_have_pose_ && !global_plan_.poses.empty()) {
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
#if MARINE_NAV_NAV2_AFTER_JAZZY
    double path_length_tolerance = 0.0;
    const bool have_tolerances =
      goal_checker->getTolerances(pose_tolerance, velocity_tolerance, path_length_tolerance);
#else
    const bool have_tolerances = goal_checker->getTolerances(pose_tolerance, velocity_tolerance);
#endif
    if (have_tolerances) {
      const double xy = pose_tolerance.position.x;
      if (std::isfinite(xy) && xy > 0.0) {
        const auto & g = global_plan_.poses.back().pose.position;
        at_goal = std::hypot(cycle_position_.x - g.x, cycle_position_.y - g.y) <= xy;
      }
    }
  }

  StallInput input;
  input.now_s = clock_->now().seconds();
  input.distance_to_go_m = cycle_distance_to_go_;
  input.command_speed = std::hypot(cmd_vel.twist.linear.x, cmd_vel.twist.linear.y);
  input.at_goal = at_goal;
  input.avoiding = avoiding_;

  const StallVerdict verdict = stall_monitor_.update(input, config);
  if (!verdict.stalled()) {
    return;
  }
  const std::string message = "CrabbingPathFollower: " + verdict.describe() +
    "; cursor segment " + std::to_string(current_segment_) + " of " +
    std::to_string(std::max<int>(0, static_cast<int>(global_plan_.poses.size()) - 1)) +
    ", " + std::to_string(global_plan_.poses.size()) + " plan poses";
  if (verdict.first) {
    // One ERROR per verdict. The verdict stays latched (re-thrown every cycle)
    // until a new goal or a restart gap. In Nav2 Jazzy the controller_server
    // applies failure_tolerance to NoValidControl only; a FailedToMakeProgress
    // ends the goal (FAILED_TO_MAKE_PROGRESS) at the first throw.
    if (cycle_have_pose_) {
      RCLCPP_ERROR(
        logger_, "%s (pose %.1f, %.1f; aborting FollowPath)", message.c_str(),
        cycle_position_.x, cycle_position_.y);
    } else {
      // No good pose this cycle: cycle_position_ is an earlier cycle's.
      RCLCPP_ERROR(
        logger_, "%s (no valid pose this cycle; aborting FollowPath)", message.c_str());
    }
  }
  throw nav2_core::FailedToMakeProgress(message);
}

void CrabbingPathFollower::setPlan(const nav_msgs::msg::Path & path)
{
  global_pub_->publish(path);

  // Reject a plan with any NaN/Inf x/y position before it touches the cursor
  // or the stored plan. The scan only checks the poses it reaches; the
  // look-ahead and curvature regulator read poses ahead of it, and a NaN there
  // reached cmd_vel. A bad plan does not get better by waiting, so this is
  // InvalidPath (the controller server aborts the action with INVALID_PATH).
  // Plan orientations are not checked: the follower never reads them, and a
  // NaN one can come from adjustPathOrientations (#119) on a line that steers
  // fine (see firstNonFinitePosition).
  const int bad_pose = firstNonFinitePosition(path.poses);
  if (bad_pose >= 0) {
    throw nav2_core::InvalidPath(
            "CrabbingPathFollower: non-finite position in plan pose " +
            std::to_string(bad_pose) + " of " + std::to_string(path.poses.size()));
  }

  // Progress-preserving localization (#99; supersedes the index-preserving
  // 2026-06-04 version). The avoidance decorator
  // (marine_nav_avoidance_controller, #59) re-issues setPlan every control
  // cycle with a same-goal path whose REPRESENTATION varies: the sparse
  // per-waypoint nominal, a dense 2 m station-resampled corridor reshape, or a
  // front-truncated re-issue. A raw index is meaningless across those — a
  // dense-path index capped onto the sparse nominal landed the cursor on the
  // FINAL leg of an 8-waypoint trackline and the boat sailed away steering
  // against it (2026-07-21 Massabesic, unh_echoboats_project11#381). The
  // cursor is therefore re-anchored GEOMETRICALLY on every same-goal re-issue
  // (mapCursorToNewPath, path_geometry.hpp): the old current segment's start
  // point is located on the new path within a bounded arc-length window. The
  // window keeps the 2026-06-04 anti-snap-back property (#250: resetting to 0
  // re-localised from the path start, and a weave/loop then snapped the cursor
  // backward, stepping the cross-track reference 5-9 m and kicking the PID)
  // and rejects capture by an adjacent parallel survey leg. The mapper may
  // land the cursor a touch behind the boat's along-track projection — the
  // forward scan in computeVelocityCommands only advances and re-advances
  // within the same cycle; it never returns a done-sentinel index, so a
  // shortened re-issue near the goal finishes via the scan + goal checker
  // instead of stalling on a zero command. Reset to segment 0 only when the
  // goal (final pose) moves more than new_plan_goal_tolerance_ — a genuinely
  // new line. The PID is likewise not reset here (only by the staleness guard
  // in computeVelocityCommands).
  const auto & poses = path.poses;
  bool new_line = true;
  if (!poses.empty() && have_last_goal_) {
    const auto & g = poses.back().pose.position;
    const double moved = std::hypot(g.x - last_goal_.x, g.y - last_goal_.y);
    new_line = moved > new_plan_goal_tolerance_.load();
  }
  if (new_line || current_segment_ < 0) {
    current_segment_ = 0;
    // A genuinely new line starts the stall monitor clean. Same-goal re-issues
    // (the avoidance decorator, every cycle) deliberately do not.
    stall_monitor_.reset();
    past_end_active_ = false;
  } else {
    bool used_global_fallback = false;
    const int mapped = mapCursorToNewPath(
      global_plan_.poses, current_segment_, poses, &used_global_fallback);
    if (used_global_fallback || std::abs(mapped - current_segment_) > 1) {
      RCLCPP_DEBUG_STREAM(
        logger_, "CrabbingPathFollower: setPlan cursor re-anchored " <<
          current_segment_ << " -> " << mapped << " (" << global_plan_.poses.size() <<
          " -> " << poses.size() << " poses" <<
          (used_global_fallback ? ", global fallback" : "") << ")");
    }
    current_segment_ = mapped;
  }
  if (!poses.empty()) {
    last_goal_ = poses.back().pose.position;
    have_last_goal_ = true;
  }

  global_plan_ = path;
}


#if MARINE_NAV_NAV2_AFTER_JAZZY
void CrabbingPathFollower::newPathReceived(const nav_msgs::msg::Path & raw_global_path)
{
  setPlan(raw_global_path);
}

geometry_msgs::msg::TwistStamped CrabbingPathFollower::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker,
  const nav_msgs::msg::Path & /*transformed_global_plan*/,
  const geometry_msgs::msg::PoseStamped & /*global_goal*/)
{
  return computeVelocityCommands(pose, velocity, goal_checker);
}
#endif

geometry_msgs::msg::TwistStamped CrabbingPathFollower::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  // Read stall.enabled once per cycle: computeVelocityCommandsImpl (which skips
  // the stall-only pose work when it is off) and checkStall use this value.
  cycle_stall_enabled_ = stall_enabled_.load();
  geometry_msgs::msg::TwistStamped cmd_vel;
  try {
    cmd_vel = computeVelocityCommandsImpl(pose, velocity, goal_checker);
  } catch (const nav2_core::ControllerException &) {
    // Thrown on purpose with its own message; the controller server logs it,
    // so no second ERROR line here. Only NoValidControl may be ridden through
    // under failure_tolerance; every other class aborts the action at once.
    throw;
  } catch (const std::exception & e) {
    // The controller server aborts the whole follow_path action on an
    // exception and logs only its what(); name the cursor and the plan so
    // the next such failure is diagnosable from the log (2026-10-21: a
    // std::bad_alloc from an out-of-bounds pose read at the end of a line
    // took every demo boat's survey line down with no context at all).
    RCLCPP_ERROR(
      logger_,
      "CrabbingPathFollower: %s in computeVelocityCommands (current_segment_ %d, "
      "%zu plan poses, pose %.1f, %.1f in %s)",
      e.what(), current_segment_, global_plan_.poses.size(),
      pose.pose.position.x, pose.pose.position.y, pose.header.frame_id.c_str());
    throw;
  }
  // Outside the try: the stall verdict logs its own single ERROR with the
  // rule and the numbers, and is re-thrown every cycle while latched.
  checkStall(cmd_vel, goal_checker);
  return cmd_vel;
}

geometry_msgs::msg::TwistStamped CrabbingPathFollower::computeVelocityCommandsImpl(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{

  int segment_count = std::max<int>(0,global_plan_.poses.size()-1);

  RCLCPP_DEBUG_STREAM(logger_, "CrabbingPathFollower: segment_count: " << segment_count << " current_segment_: " << current_segment_ << " pose: " << to_yaml(pose));

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = pose.header.frame_id;
  cmd_vel.header.stamp = clock_->now();

  // Every return path below leaves cycle_distance_to_go_ / cycle_position_ for
  // the stall monitor (checkStall), so a zero command is accounted for too.
  // The distance starts the cycle as NaN (no information to the monitor), so a
  // cycle without a good pose feeds no made-up distance: a 0 here would seed
  // or lower rule 1's reference and could lock it.
  cycle_have_pose_ = false;
  cycle_distance_to_go_ = std::numeric_limits<double>::quiet_NaN();

  // With stall detection on, the transform runs before the early return below
  // so the stall monitor sees the position on a zero-command cycle too. With it
  // off, the transform runs only after the early return, as before the stall
  // wiring: the early path then does no TF lookup (no TF ERROR line, no wait of
  // transform_tolerance). On failure pose_in_plan stays at (0,0), which the
  // scan below would take for the vehicle's position (a map origin past the
  // end of the line reads as done), so a failed transform or a non-finite pose
  // is never handed to the stall monitor or the scan.
  const bool stall_on = cycle_stall_enabled_;
  geometry_msgs::msg::PoseStamped pose_in_plan;
  bool have_transform = false;
  if (stall_on) {
    have_transform = nav2_util::transformPoseInTargetFrame(
      pose, pose_in_plan, *tf_,
      costmap_ros_->getGlobalFrameID(),
      transform_tolerance_);
    if (have_transform && isFinitePose(pose_in_plan.pose)) {
      cycle_position_ = pose_in_plan.pose.position;
      cycle_have_pose_ = true;
    }
  }

  // No plan yet (cursor -1) or nothing to traverse (fewer than two poses):
  // zero command. With stall.enabled, the stall monitor's rule 2 ends a goal
  // that sits here. A bad transform or a non-finite pose also returns the zero
  // command here, as before the stall wiring: the throws below apply only once
  // there is a line to follow.
  if(current_segment_ < 0 || segment_count == 0)
  {
    if (cycle_have_pose_) {
      cycle_distance_to_go_ =
        distanceToGo(global_plan_.poses, segment_count, pose_in_plan.pose.position);
    }
    return cmd_vel;
  }

  // The done sentinel (current_segment_ == segment_count, the boat was past
  // the end of the last segment on an earlier cycle) is NOT a latch: the
  // re-localisation and the forward scan below start from the last segment
  // (start_segment, a local) and decide again. A boat that drifted back
  // alongside the line re-engages instead of sitting on a zero command for
  // good (2026-10-22 demo: bluefin and beluga, bare follower). If it is still
  // past the end, the scan reports done again. current_segment_ itself is not
  // touched until the scan accepts this cycle's input.

  // Snapshot the atomic once per cycle so the speed-limit math and the
  // DEBUG log below see the same value, even if a SetParameters update
  // lands mid-cycle. (`desired_speed_` is `std::atomic<double>` so
  // individual `load()`s are already tear-free; this is about
  // intra-cycle consistency, not tearing.)
  const double desired_speed_snapshot = desired_speed_.load();
  double target_speed = desired_speed_snapshot;
  if (speed_limit_ > 0.0)
  {
    if(speed_limit_is_percentage_)
      target_speed = std::min(target_speed, desired_speed_snapshot * speed_limit_ / 100.0);
    else
      target_speed = std::min(target_speed, speed_limit_);
  }

  RCLCPP_DEBUG_STREAM(logger_, "CrabbingPathFollower: target_speed: " << target_speed << " desired_speed_: " << desired_speed_snapshot << " speed_limit_: " << speed_limit_ << " speed_limit_is_percentage_: " << speed_limit_is_percentage_);

  // With stall detection on the transform ran above, before the early return.
  if (!stall_on) {
    have_transform = nav2_util::transformPoseInTargetFrame(
      pose, pose_in_plan, *tf_,
      costmap_ros_->getGlobalFrameID(),
      transform_tolerance_);
  }
  if (!have_transform) {
    throw nav2_core::ControllerTFError(
            "CrabbingPathFollower: could not transform the vehicle pose from " +
            pose.header.frame_id + " to " + costmap_ros_->getGlobalFrameID());
  }

  // A NaN/Inf position would make the cursor scan read as "past the end" and
  // stop the boat with no log, and a NaN/Inf orientation would put a NaN yaw
  // rate on cmd_vel; reject either with a message instead. A bad vessel
  // sample can be transient (one bad fix), so this is NoValidControl: with
  // failure_tolerance > 0 the controller server publishes a zero command and
  // tries again next cycle; with failure_tolerance 0 it aborts the action.
  // Nothing in the follower's steering state (cursor, PID, slew limiter) has
  // changed yet this cycle; only the per-cycle stall bookkeeping was cleared
  // above, and checkStall does not run on a cycle that throws.
  if (!isFinitePose(pose_in_plan.pose)) {
    const auto & q = pose_in_plan.pose.orientation;
    throw nav2_core::NoValidControl(
            "CrabbingPathFollower: non-finite vehicle pose: position (" +
            std::to_string(pose_in_plan.pose.position.x) + ", " +
            std::to_string(pose_in_plan.pose.position.y) + "), orientation (" +
            std::to_string(q.x) + ", " + std::to_string(q.y) + ", " +
            std::to_string(q.z) + ", " + std::to_string(q.w) + ") in " +
            pose_in_plan.header.frame_id);
  }

  using marine_nav_utilities::gz4d::AngleDegrees;
  using marine_nav_utilities::gz4d::AngleRadians;
  using marine_nav_utilities::gz4d::AngleRadiansZeroCentered;

  double segment_distance = 0.0;
  double vehicle_distance = 0.0;
  double sin_error_azimuth = 0.0;
  double progress = 0.0;
  geometry_msgs::msg::PoseStamped p1;
  geometry_msgs::msg::PoseStamped p2;
  AngleRadians segment_azimuth;

  // Bounded backward re-localization (at most one segment per cycle). The
  // forward scan below only ever advances the cursor; if a same-goal path
  // reshape moved a vertex *ahead* of the boat, the cursor would stay too far
  // forward and measure cross-track against a segment the boat hasn't reached.
  // If the boat now projects behind the current segment's start, step back one
  // segment. The single-step bound is deliberate: it lets a reshape re-localize
  // without a weave/loop snapping the cursor all the way back to the start (the
  // regression this change fixes). The step back goes into a local,
  // start_segment, seeded from the cursor with the done sentinel (or any cursor
  // above the last segment) stepped back onto the last segment, so
  // start_segment is in [1, segment_count-1] inside this guard and indexing
  // start_segment+1 stays in range. current_segment_ is assigned only after
  // the scan below accepts its input: a bad vessel sample that ends this cycle
  // in NoValidControl must not leave the cursor stepped back (or off the
  // sentinel), or every bad sample under failure_tolerance would step it back
  // one more segment and defeat the one-step bound.
  int start_segment = std::min(current_segment_, segment_count - 1);
  if (start_segment > 0) {
    const double proj = alongTrackProjection(
      global_plan_.poses[start_segment].pose.position,
      global_plan_.poses[start_segment + 1].pose.position,
      pose_in_plan.pose.position);
    if (proj < 0.0) {
      start_segment--;
    }
  }

  // Forward scan of the cursor (scanForward, path_geometry.hpp): advance until
  // the boat projects before the end of a segment, or report done when it is
  // past the end of the LAST one. The scan used to live in-line here and read
  // poses[segment_count + 1], one past the plan, after advancing the cursor
  // onto the done sentinel: std::bad_alloc on every overrun line (2026-10-21).
  {
    const CursorScan scan =
      scanForward(global_plan_.poses, start_segment, pose_in_plan.pose.position);
    if (scan.non_finite_input) {
      // The vehicle position was checked above and setPlan rejects a plan with
      // a NaN/Inf position, so this is reached only when finite but huge
      // coordinates overflow to Inf (or defensively). scan.bad_segment says
      // which input was bad, from each input's own magnitude. Plan-side, or
      // when the scan cannot tell: InvalidPath, the action aborts. Vessel-side
      // only when the segment's end points are provably sane and the vessel's
      // own coordinates are what is huge (kSaneCoordinateLimit): a bad vessel
      // sample, treated like the non-finite vessel pose above: NoValidControl,
      // so failure_tolerance can ride through it. No member state has changed this cycle on either
      // path: the back-step above is still in the local start_segment, and
      // current_segment_, last_update_time_, the slew limiter and the PID are
      // all assigned only after this check.
      if (scan.bad_segment) {
        throw nav2_core::InvalidPath(
                "CrabbingPathFollower: non-finite segment geometry (NaN/Inf, or coordinates "
                "so large its length or its distance to the vehicle overflows) at segment " +
                std::to_string(scan.segment) + " of " +
                std::to_string(global_plan_.poses.size()) + " plan poses, vehicle at (" +
                std::to_string(pose_in_plan.pose.position.x) + ", " +
                std::to_string(pose_in_plan.pose.position.y) + ")");
      }
      throw nav2_core::NoValidControl(
              "CrabbingPathFollower: vehicle position (" +
              std::to_string(pose_in_plan.pose.position.x) + ", " +
              std::to_string(pose_in_plan.pose.position.y) + ") is so far from segment " +
              std::to_string(scan.segment) + " of " +
              std::to_string(global_plan_.poses.size()) +
              " plan poses that its distance overflows (NaN/Inf)");
    }
    current_segment_ = scan.segment;
    if (stall_on) {
      cycle_distance_to_go_ =
        distanceToGo(global_plan_.poses, current_segment_, pose_in_plan.pose.position);
    }
    if (scan.done) {
      // Past the end of the last segment, and the goal checker has not
      // accepted the boat (the controller_server ends the goal when it does).
      // pastEndCommand: with past_end_speed_factor 0 the zero command, every
      // cycle, until the goal checker or a re-plan ends the goal (with
      // stall.enabled, the stall monitor's rule 2 also ends it after
      // stall.zero_command_timeout_s, checkStall); above 0, steer back to the
      // final pose at the reduced past-end speed, and a boat that circles
      // without closing on the final pose leaves the distance to go where it
      // was, so (with stall.enabled) rule 1 ends the goal. Not a latch either
      // way: a boat that comes back alongside the last segment follows the
      // path again on the next cycle. pastEndCommand logs one INFO line per
      // 10 s per follower instance while the boat is past the end.
      return pastEndCommand(pose_in_plan, target_speed, cmd_vel);
    }
    if (past_end_active_) {
      past_end_active_ = false;
      // Per follower instance, at most once per 5 s (RCLCPP_INFO_THROTTLE's
      // state is per call site, shared by every instance in the process).
      const double now_s = clock_->now().seconds();
      if (!(now_s - last_back_alongside_log_s_ < 5.0) || now_s < last_back_alongside_log_s_) {
        last_back_alongside_log_s_ = now_s;
        RCLCPP_INFO(
          logger_,
          "CrabbingPathFollower: back alongside segment %d of %d; following the path",
          current_segment_, segment_count);
      }
    }
    p1 = global_plan_.poses[current_segment_];
    p2 = global_plan_.poses[current_segment_ + 1];
    segment_azimuth = AngleRadians(scan.segment_azimuth);
    segment_distance = scan.segment_distance;
    vehicle_distance = scan.vehicle_distance;
    sin_error_azimuth = scan.sin_error_azimuth;
    progress = scan.progress;
  }

  rclcpp::Time timestamp(pose.header.stamp);

  if(last_update_time_.nanoseconds() == 0 ||  (timestamp - last_update_time_) > pid_reset_threshold_ || (timestamp - last_update_time_).seconds() < 0.0)
  {
    pid_->reset();
    // Re-seed the slew limiter on a fresh start (first call / post-gap resume /
    // clock jump) so the next cycle snaps to the current cross-track error
    // instead of ramping out from a stale value, matching the PID reset.
    slew_initialized_ = false;
    last_update_time_ = timestamp;
  }
  auto dt = timestamp - last_update_time_;
  last_update_time_ = timestamp;

  auto cross_track_error = vehicle_distance*sin_error_azimuth;

  // Slew-limit the cross-track error fed to the PID (#66). A discontinuous
  // reference step — a planner replan or the avoidance decorator reshaping the
  // line under the boat — would otherwise jump this error several metres in one
  // cycle and slam the controller into an over-correction (the hunting /
  // 360-loop family; #250 RCA). slewLimitError ramps it in at
  // cross_track_error_slew_rate_ (m/s) instead: real lateral drift changes far
  // slower than a sane rate, so genuine tracking is untouched, while an
  // instantaneous jump is absorbed. Rate 0 disables (passes the raw error). The
  // raw cross_track_error is still logged below as the true tracking error.
  const double pid_cross_track_error = slewLimitError(
    slewed_cross_track_error_, slew_initialized_, cross_track_error,
    cross_track_error_slew_rate_.load(), dt.seconds());
  const double pid_output = pid_->compute_command(pid_cross_track_error, dt);
  // clampPostScheduleCrab below turns a non-finite angle into 0, so a NaN/Inf
  // PID output would otherwise never reach the final isFiniteTwist check and
  // its PID reset. Reject it here with the same reset and NoValidControl.
  // The scan check keeps the error finite, so this is defensive. As at the
  // final check, current_segment_, last_update_time_ and the slewed error
  // have already advanced this cycle; the PID and the slew limiter are reset.
  if (!std::isfinite(pid_output)) {
    pid_->reset(false);
    slew_initialized_ = false;
    throw nav2_core::NoValidControl(
            "CrabbingPathFollower: non-finite PID output (" + std::to_string(pid_output) +
            ") for cross-track error " + std::to_string(pid_cross_track_error) +
            " at segment " + std::to_string(current_segment_) + " of " +
            std::to_string(global_plan_.poses.size()) + " plan poses");
  }
  auto crab_angle = AngleDegrees(pid_output);

  // Speed-normalize the cross-track gain (#76). The outer loop's effective gain
  // is proportional to commanded speed v (ė ≈ v·sin(crab)), so fixed PID gains
  // lose stability margin as speed rises (a speed-dependent limit cycle; Lake
  // Massabesic, unh_echoboats_project11#289). Scaling crab_angle by
  // gain_ref_speed / max(v, v_min) cancels that plant gain v.
  //
  // We use the COMMANDED target_speed (the default_speed / speed-limit value from
  // L410), NOT the measured speed and NOT the per-pose trajectory speed derived
  // below. Using commanded speed keeps the gain term out of the measured-speed
  // feedback path: a gain that varied with the boat's *measured* speed would
  // itself be a dynamic element coupled into the loop (gain ↔ response feedback),
  // which is exactly the kind of speed-dependent dynamics this fix removes. The
  // gain_v_min floor keeps the divisor strictly positive so creep / station-keep
  // (target_speed → 0) can't blow the gain up or divide by zero. Snapshot both
  // atomics once (tear-free, matching the lookahead_* snapshot idiom). Default
  // gain_ref_speed = 0 leaves crab_angle unchanged (disabled).
  crab_angle = AngleDegrees(gainScheduleScale(
    crab_angle.value(), pid_gain_ref_speed_.load(), pid_gain_v_min_.load(),
    target_speed));

  // The schedule multiplies AFTER the PID's own ±90° clamp, so a railed PID ×
  // factor > 1 pushes the scheduled crab past perpendicular — past 90° the
  // along-track component of target_heading goes negative and the heading loop
  // locks onto a stable wrong course (2026-07-21 Massabesic sail-away, #100 /
  // unh_echoboats_project11#381). Clamp the SCHEDULED angle to ±85°; see
  // clampPostScheduleCrab for why the limit is a constant (correctness
  // invariant, not a knob) and why the PID's internal clamp stays at ±90°
  // (windup already bounded inside the PID).
  crab_angle = AngleDegrees(clampPostScheduleCrab(crab_angle.value()));

  AngleRadians heading(tf2::getYaw(pose_in_plan.pose.orientation));

  RCLCPP_DEBUG_STREAM(logger_, "CrabbingPathFollower: progress: " << progress << " cross_track_error: " << cross_track_error << " crab_angle: " << crab_angle.value() << " heading: " << heading.value() << " segment_azimuth: " << segment_azimuth.value());

  // Base heading: the local segment azimuth (default), or — with look-ahead
  // enabled — the path tangent at the look-ahead point `lookahead` metres ahead
  // on the path (the azimuth of the segment that point falls on), which
  // anticipates bends instead of reacting to them. Deliberately NOT the
  // boat-to-point bearing: that would fold cross-track correction into
  // base_heading and double-count with the crab PID, which already corrects
  // cross-track error (#91). This segment-tangent base_heading steps discretely
  // as the look-ahead point crosses a vertex from one segment to the next. That
  // step is smoothed downstream by the external velocity_smoother, which
  // enforces the physical yaw rate/accel limits: the controller-level
  // max_yaw_rate_ clamp on the yaw command (crabbing_path_follower.h:107-111)
  // defaults to ±pi rad/s and so is effectively a no-op at default params — a
  // safety bound, not the real rate limiter. The
  // look-ahead distance is fixed (lookahead_distance_) or speed-scaled
  // (lookahead_time_ > 0: L = max(lookahead_min_distance_, V*time)).
  // Snapshot the live-tunable atomics once so a mid-cycle `ros2 param set`
  // can't tear the control law.
  const double lookahead_distance = lookahead_distance_.load();
  const double lookahead_time = lookahead_time_.load();
  const double lookahead_min_distance = lookahead_min_distance_.load();

  AngleRadians base_heading = segment_azimuth;
  double lookahead = lookahead_distance;
  if (lookahead_time > 0.0) {
    // Speed-scaled horizon. Note target_speed here is the commanded speed
    // (default_speed / speed-limit); the per-pose-timestamp trajectory speed
    // is derived later (below), so lookahead_time scales off the commanded
    // speed, not the trajectory-derived one.
    lookahead = std::max(lookahead_min_distance, target_speed * lookahead_time);
  }
  // Hoisted out of the `if` so the full-lookahead point is in scope at the
  // curvature-regulation site below (which reuses it as the third circumfit
  // point). Zero-initialised; only read there when lookahead > 0.0, the same
  // guard that fills it here.
  geometry_msgs::msg::Point la_point;
  if (lookahead > 0.0) {
    // progress is the boat's signed projection along the current segment; it is
    // clamped to [0, seg_len] inside lookaheadPoint, so a boat sitting behind
    // the segment start measures the horizon from the segment start.
    la_point = lookaheadPoint(
      global_plan_.poses, current_segment_, progress, lookahead);
    base_heading = AngleRadians(lookaheadSegmentAzimuth(
      global_plan_.poses, current_segment_, progress, lookahead));
  }

  // Superpose the two references. In the straight regime base_heading and the
  // crab PID's cross-track reference share the SAME segment, and the closed-loop
  // cross-track convergence is provable (the crab loop alone; #76/#91). With
  // look-ahead enabled through a bend the references are MIXED: base_heading is
  // the tangent of the segment `lookahead` metres AHEAD while crab_angle still
  // corrects cross-track on the CURRENT segment, so during the vertex transition
  // the superposition is a heuristic, not a proven-convergent law. It is bounded
  // (crab_angle is clamped; base_heading steps by the turn at each crossed
  // vertex — usually one per cycle, but on dense/short-segment plans the
  // look-ahead point may cross several vertices in a single cycle),
  // self-corrects once the boat and its look-ahead point are on the same
  // segment again, and — being the whole point of #91 — anticipates the bend
  // rather than reacting to it. The bend-regime transition is verified by the
  // sim/log monotonic cross-track decay check owed at review-code (no offline
  // simulator here), not by a unit test.
  AngleRadians target_heading = base_heading + crab_angle;

  // Inner heading loop: proportional heading-error -> yaw rate, with a tunable
  // gain and a clamp to the achievable yaw envelope. Defaults (gain 1.0, clamp
  // +/-pi) reproduce the previous ZeroCentered-wrap behaviour. The
  // velocity_smoother still enforces the physical rate/accel limits downstream.
  const double heading_error =
    AngleRadiansZeroCentered(target_heading - heading).value();
  const double heading_rate_gain = heading_rate_gain_.load();
  const double max_yaw_rate = max_yaw_rate_.load();
  cmd_vel.twist.angular.z =
    std::clamp(heading_rate_gain * heading_error, -max_yaw_rate, max_yaw_rate);

  rclcpp::Time segment_start_time = p1.header.stamp;
  rclcpp::Time segment_end_time = p2.header.stamp;
  if(segment_start_time.nanoseconds() != 0 && segment_end_time.nanoseconds() != 0 && segment_end_time > segment_start_time)
  {
    auto dt = segment_end_time - segment_start_time;
    target_speed = segment_distance/dt.seconds();
  }

  // Turn-speed regulation (#87). Slow the commanded surge in proportion to how
  // hard the boat is crabbing, BEFORE the cos_crab division below inflates it.
  // Applied here — after the trajectory-speed rederivation block above (which
  // overwrites target_speed on timestamped trajectories) and immediately before
  // the division — so the regulation lands on whatever speed actually feeds
  // linear.x, on both commanded-speed and trajectory-speed paths. Snapshot both
  // atomics once (tear-free, matching the lookahead_* / gain-schedule idiom).
  // Default turn_speed_max_crab_deg = 0 leaves target_speed unchanged (disabled).
  //
  // NOTE: crab_angle here is the POST-gain-schedule, POST-clamp value — scaled
  // by gainScheduleScale and then clamped to ±85° by clampPostScheduleCrab
  // above (#100), so when gain_ref_speed > 0 the regulation input is
  // speed-scaled and bounded inside ±90°. That is intentional and internally
  // consistent: the cos_crab division below consumes the same angle, so
  // regulation tracks the crab the boat is actually commanded to hold.
  const double turn_max_crab = turn_speed_max_crab_deg_.load();
  const double turn_min_factor = turn_speed_min_factor_.load();
  const double turn_factor =
    turnSpeedFactor(crab_angle.value(), turn_max_crab, turn_min_factor);

  // Anticipatory curvature regulation (#89). The turn_factor above is reactive
  // (it responds to the crab angle already commanded); this composes in the
  // anticipatory half by slowing the boat for the path curvature *ahead*, before
  // the turn apex. The circumscribed-circle radius is fit through three
  // PATH-REFERENCED points, all from lookaheadPoint():
  //   1. the along-track projection of the boat onto the current segment (walk 0 m
  //      forward -> the foot the controller tracks from),
  //   2. the half-lookahead point, and
  //   3. the full-lookahead point (la_point, reused from the base-heading calc).
  // Using the on-path projection as the first point — NOT pose_in_plan.pose.position
  // (the boat's raw actual position) — keeps curvature a pure property of the path:
  // cross-track error (wind/current pushing the boat off the line) would otherwise
  // inflate the apparent curvature and double-count with the crab-angle regulator.
  // Snapshot the atomic once (tear-free, matching the turn_speed_* idiom). Disabled
  // (factor 1.0) when the min-radius is 0 (the default) or look-ahead is off; the
  // shared turn_min_factor floors the slowdown (one knob for both regulators).
  const double curvature_min_radius = turn_speed_curvature_min_radius_.load();
  double curvature_factor = 1.0;
  if (lookahead > 0.0 && curvature_min_radius > 0.0) {
    const auto foot_point =
      lookaheadPoint(global_plan_.poses, current_segment_, progress, 0.0);
    const auto half_point =
      lookaheadPoint(global_plan_.poses, current_segment_, progress, lookahead / 2.0);
    const double curvature_radius =
      circumscribedRadius(foot_point, half_point, la_point);
    curvature_factor =
      curvatureSpeedFactor(curvature_radius, curvature_min_radius, turn_min_factor);
  }

  // Compose the reactive and anticipatory factors via min(): whichever regime
  // demands the greater slowdown wins, and each is <= 1.0 so the boat can only
  // slow, never speed up.
  const double combined_factor = std::min(turn_factor, curvature_factor);
  const double regulated_target_speed = target_speed * combined_factor;

  RCLCPP_DEBUG_STREAM(logger_, "CrabbingPathFollower: turn_speed regulation turn_factor: " << turn_factor << " curvature_factor: " << curvature_factor << " combined_factor: " << combined_factor << " target_speed " << target_speed << " -> regulated: " << regulated_target_speed);

  double cos_crab = std::max(cos(crab_angle), 0.5);
  cmd_vel.twist.linear.x = regulated_target_speed/cos_crab;

  RCLCPP_DEBUG_STREAM(logger_, "CrabbingPathFollower: regulated target_speed: " << regulated_target_speed << " adjusted for crab angle: " << cmd_vel.twist.linear.x);

  // Last line of defence: the plan and the vessel pose are checked above, and
  // a non-finite PID output is rejected where it is computed, so a NaN/Inf
  // here is an internal fault (a non-finite regulator or speed term). Never
  // put it on cmd_vel. Reset the PID and the slew limiter so a poisoned
  // integral does not make every later cycle fail too, and throw NoValidControl
  // so the controller server's failure_tolerance can ride through one cycle.
  // Unlike the bad-input rejections above, this cycle has already advanced
  // state: current_segment_ (the scan's accepted cursor), last_update_time_,
  // the slewed cross-track error and the PID's own state. The cursor and the
  // time stay advanced (they describe where the boat is and when it was last
  // seen); the PID and the slew limiter are reset here.
  // reset(false), not reset(): the no-argument PidROS::reset() reads the ROS
  // parameter <plugin>.pid.save_i_term and keeps the integral when it is true.
  // reset(bool) exists in every control_toolbox 4.x release (4.0 on); the
  // AntiWindupStrategy initialize_from_args above already needs 4.5 or later.
  if (!isFiniteTwist(cmd_vel.twist)) {
    pid_->reset(false);
    slew_initialized_ = false;
    throw nav2_core::NoValidControl(
            "CrabbingPathFollower: non-finite command (linear.x " +
            std::to_string(cmd_vel.twist.linear.x) + ", angular.z " +
            std::to_string(cmd_vel.twist.angular.z) + ") at segment " +
            std::to_string(current_segment_) + " of " +
            std::to_string(global_plan_.poses.size()) + " plan poses");
  }

  if(visualize_)
  {
    publish_visualization(cmd_vel);
  }

  return cmd_vel;

}

geometry_msgs::msg::TwistStamped CrabbingPathFollower::pastEndCommand(
  const geometry_msgs::msg::PoseStamped & pose_in_plan, double commanded_speed,
  geometry_msgs::msg::TwistStamped cmd_vel)
{
  // Only reached from computeVelocityCommandsImpl's scan.done branch, which
  // needs at least two poses (the no-plan / single-pose case returned before).
  const auto & poses = global_plan_.poses;
  const auto & p1 = poses[poses.size() - 2];
  const auto & p2 = poses.back();

  // Snapshot the live tunables once (tear-free, as elsewhere).
  const double speed_factor = past_end_speed_factor_.load();
  const double min_speed_factor = past_end_min_speed_factor_.load();
  const PastEndSteering steer = pastEndSteering(
    pose_in_plan.pose.position, tf2::getYaw(pose_in_plan.pose.orientation),
    p1.pose.position, p2.pose.position, speed_factor, min_speed_factor);

  // One past-the-end INFO line, steering or not, at most once per 10 s per
  // follower instance (not per goal; RCLCPP_INFO_THROTTLE's state is per call
  // site, shared by every instance in the process). It used to be silent, so a
  // boat sitting here looked stuck with nothing in the log; it can print once
  // on a normal arrival. past_end_active_ marks the spell for the "back
  // alongside" line.
  past_end_active_ = true;
  const double now_s = clock_->now().seconds();
  const bool log_now =
    !(now_s - last_past_end_log_s_ < 10.0) || now_s < last_past_end_log_s_;
  if (log_now) {
    last_past_end_log_s_ = now_s;
  }
  const int segment_count = static_cast<int>(poses.size()) - 1;

  if (!(speed_factor > 0.0)) {
    // Switched off (the default): the zero command, as before 2026-10-22.
    // With stall.enabled, the stall monitor's rule 2 ends a goal that sits
    // here.
    if (log_now) {
      RCLCPP_INFO(
        logger_,
        "CrabbingPathFollower: past the end of the path (segment cursor %d of %d, "
        "vessel at %.1f, %.1f in %s, %.1f m from the final pose), commanding zero "
        "until the goal checker, a re-plan or (with stall.enabled) the stall monitor "
        "ends the goal",
        current_segment_, segment_count, pose_in_plan.pose.position.x,
        pose_in_plan.pose.position.y, pose_in_plan.header.frame_id.c_str(), steer.distance);
    }
    return cmd_vel;
  }

  // The path speed on the last segment, by the same rule as on the path: the
  // commanded speed, unless the last segment's pose stamps give a trajectory
  // speed (distance / time), which then wins. Read only with steering on: the
  // rclcpp::Time conversion throws on a negative stamp, and the switched-off
  // branch above must return the zero command whatever the plan's stamps are.
  double path_speed = commanded_speed;
  {
    const rclcpp::Time start_time = p1.header.stamp;
    const rclcpp::Time end_time = p2.header.stamp;
    if (start_time.nanoseconds() != 0 && end_time.nanoseconds() != 0 && end_time > start_time) {
      const double length = std::hypot(
        p2.pose.position.x - p1.pose.position.x, p2.pose.position.y - p1.pose.position.y);
      path_speed = length / (end_time - start_time).seconds();
    }
  }

  // The bearing to the final pose through the same heading loop as on the
  // path. No crab angle: the cross-track PID corrects the offset from a
  // segment, and on the line of sight to the final pose that offset is zero by
  // construction; a current is absorbed by re-aiming at the final pose every
  // cycle. The PID is not run here, so its state is kept for the path; a
  // past-end spell longer than pid.reset_threshold_seconds restarts it when
  // the boat is back alongside, like any other pause.
  const double heading_rate_gain = heading_rate_gain_.load();
  const double max_yaw_rate = max_yaw_rate_.load();
  cmd_vel.twist.angular.z =
    std::clamp(heading_rate_gain * steer.heading_error, -max_yaw_rate, max_yaw_rate);
  cmd_vel.twist.linear.x = std::max(path_speed, 0.0) * steer.speed_fraction;

  if (log_now) {
    RCLCPP_INFO(
      logger_,
      "CrabbingPathFollower: past the end of the path (segment cursor %d of %d, "
      "vessel at %.1f, %.1f in %s, %.1f m from the final pose, heading error %.0f deg); "
      "steering back to it at %.2f m/s (path speed %.2f m/s)",
      current_segment_, segment_count, pose_in_plan.pose.position.x,
      pose_in_plan.pose.position.y, pose_in_plan.header.frame_id.c_str(), steer.distance,
      steer.heading_error * 180.0 / M_PI, cmd_vel.twist.linear.x, path_speed);
  }
  RCLCPP_DEBUG_STREAM(
    logger_, "CrabbingPathFollower: past end: distance " << steer.distance << " bearing " <<
      steer.bearing << " heading_error " << steer.heading_error << " speed_fraction " <<
      steer.speed_fraction << " linear.x " << cmd_vel.twist.linear.x << " angular.z " <<
      cmd_vel.twist.angular.z);

  // The same last-line check as the path branch's: no non-finite path is
  // known (the vessel pose and the plan are checked before this), so this is
  // insurance.
  if (!isFiniteTwist(cmd_vel.twist)) {
    pid_->reset(false);
    slew_initialized_ = false;
    throw nav2_core::NoValidControl(
            "CrabbingPathFollower: non-finite past-the-end command (linear.x " +
            std::to_string(cmd_vel.twist.linear.x) + ", angular.z " +
            std::to_string(cmd_vel.twist.angular.z) + ") at segment " +
            std::to_string(current_segment_) + " of " +
            std::to_string(global_plan_.poses.size()) + " plan poses");
  }

  if (visualize_) {
    publish_visualization(cmd_vel);
  }
  return cmd_vel;
}

void CrabbingPathFollower::publish_visualization(
  const geometry_msgs::msg::TwistStamped & cmd_vel)
{
  if(!visualize_)
    return;

  visualization_msgs::msg::MarkerArray marker_array;

  std::array<std_msgs::msg::ColorRGBA, 3> colors;
  // past_color
  colors[0].r = 0.25;
  colors[0].g = 0.25;
  colors[0].b = 0.25;
  colors[0].a = 0.5;
  // current_color — magenta, not green: CAMP reserves red/green for the plan's
  // editable/locked state (waypoint.cpp darkRed/darkGreen), so the active
  // segment uses magenta to stay distinct from a locked (sent) plan line.
  colors[1].r = 0.85;
  colors[1].g = 0.1;
  colors[1].b = 0.85;
  colors[1].a = 0.75;
  // future_color
  colors[2].r = 0.25;
  colors[2].g = 0.25;
  colors[2].b = 0.75;
  colors[2].a = 0.5;

  if(!global_plan_.poses.empty())
  {
    const auto& poses = global_plan_.poses;
    std::vector<visualization_msgs::msg::Marker> markers(3);
    for(int i = 0; i < markers.size(); i++)
    {
      markers[i].header.frame_id = poses.front().header.frame_id;
      markers[i].header.stamp = cmd_vel.header.stamp;
      markers[i].id = i;
      markers[i].ns = plugin_name_;
      markers[i].action = visualization_msgs::msg::Marker::ADD;
      markers[i].type = visualization_msgs::msg::Marker::LINE_STRIP;
      markers[i].pose.orientation.w = 1.0;
      markers[i].color = colors[i];
      markers[i].scale.x = 1.0;
      markers[i].lifetime = rclcpp::Duration::from_seconds(2.0);
    }

    int markers_index = 0; // start with past
    for(int i = 0; i < poses.size()-1; i++)
    {
      // still working on past markers?
      if(markers_index == 0)
      {
        // did we reach the current segment?
        if(i == current_segment_)
        {
          // add the final point if necessary
          if(!markers[0].points.empty())
            markers[0].points.push_back(poses[i].pose.position);
          // add current segment
          markers[1].points.push_back(poses[i].pose.position);
          markers[1].points.push_back(poses[i+1].pose.position);
          // rest will be assigned to future
          markers_index = 2;
          continue; // so we don't add to future on this iteration
        }
      }
      markers[markers_index].points.push_back(poses[i].pose.position);
    }
    // add last position to complete the segment, if necessary
    if(!markers[markers_index].points.empty())
      markers[markers_index].points.push_back(poses.back().pose.position);

    for(const auto& marker: markers)
      marker_array.markers.push_back(marker);
  }


  visualization_publisher_->publish(marker_array);
}

} // namespace marine_nav_crabbing_path_follower

PLUGINLIB_EXPORT_CLASS(marine_nav_crabbing_path_follower::CrabbingPathFollower, nav2_core::Controller)
