#include "marine_nav_crabbing_path_follower/end_gate_goal_checker.hpp"

#include <cmath>
#include <stdexcept>
#include <limits>
#include <string>
#include <vector>

#include "marine_nav_crabbing_path_follower/end_gate.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace nav2_compat = marine_nav_utilities::nav2_compat;

namespace marine_nav_crabbing_path_follower
{

namespace
{
struct GateTunable
{
  const char * suffix;
  double default_value;
  const char * description;
};

// [0, kMaxValue] is the descriptor band (Jazzy); initialize and the callback
// enforce it, finite, on every distribution.
constexpr double kMaxValue = 1000.0;

constexpr GateTunable kGateTunables[] = {
  {"corridor_half_width", 20.0,
    "End gate: crossing the perpendicular through the goal pose counts as reached "
    "within this distance of the line (m; 0 disables the gate)."},
  {"xy_goal_tolerance", 5.0,
    "End gate: also reached within this radius of the goal (m; 0 disables the radius)."},
};

// Read a numeric parameter (double or integer); false for any other type.
bool readNumber(const rclcpp::Parameter & p, double & out)
{
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    out = p.as_double();
    return true;
  }
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    out = static_cast<double>(p.as_int());
    return true;
  }
  return false;
}
}  // namespace

void EndGateGoalChecker::initialize(
  const nav2_compat::PluginNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>/*costmap_ros*/)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error(plugin_name + ": parent node expired during initialize()");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  for (const auto & t : kGateTunables) {
    const std::string pname = plugin_name_ + "." + t.suffix;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = 0.0;
    range.to_value = kMaxValue;
    range.step = 0.0;
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = t.description;
#if MARINE_NAV_NAV2_AFTER_JAZZY
    // rclcpp after Jazzy rejects any non-double value of a parameter that has
    // a floating_point_range, dynamic typing or not; no range in the
    // descriptor, the checks below and in the callback enforce [0, kMaxValue].
    (void)range;
#else
    descriptor.floating_point_range.push_back(range);
#endif
    // Dynamic typing so an integer YAML value (`corridor_half_width: 40`) is
    // accepted at declare instead of throwing InvalidParameterTypeException
    // and failing controller_server bring-up; the value is coerced below and
    // in the callback. rclcpp range-checks only doubles against a
    // floating_point_range, so the callback's finite >= 0 check is the guard.
    descriptor.dynamic_typing = true;
    nav2_compat::declare_parameter_if_not_declared(
      node, pname, rclcpp::ParameterValue(t.default_value), descriptor);

    std::atomic<double> & target = std::string(t.suffix) == "corridor_half_width" ?
      corridor_half_width_ : xy_goal_tolerance_;
    double v = t.default_value;
    if (readNumber(node->get_parameter(pname), v) && std::isfinite(v) && v >= 0.0 &&
      v <= kMaxValue)
    {
      target.store(v);
    } else {
      RCLCPP_WARN(
        logger_,
        "EndGateGoalChecker: %s=%s invalid (need a finite number in [0, 1000]); using %.3f",
        pname.c_str(), node->get_parameter(pname).value_to_string().c_str(), t.default_value);
      target.store(t.default_value);
    }
  }

  params_cb_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : params) {
        std::atomic<double> * target = nullptr;
        if (p.get_name() == plugin_name_ + ".corridor_half_width") {
          target = &corridor_half_width_;
        } else if (p.get_name() == plugin_name_ + ".xy_goal_tolerance") {
          target = &xy_goal_tolerance_;
        } else {
          continue;
        }
        double v = 0.0;
        if (!readNumber(p, v) || !std::isfinite(v) || v < 0.0 || v > kMaxValue) {
          result.successful = false;
          result.reason = p.get_name() + " must be a finite number in [0, " +
            std::to_string(kMaxValue) + "]; got '" +
          p.value_to_string() + "'";
          return result;
        }
        const double prev = target->load();
        if (v != prev) {
          target->store(v);
          RCLCPP_INFO(
            logger_, "EndGateGoalChecker: %s updated %.3f -> %.3f", p.get_name().c_str(), prev, v);
        }
      }
      return result;
    });

  RCLCPP_INFO(
    logger_, "EndGateGoalChecker %s: corridor_half_width %.1f m, xy_goal_tolerance %.1f m",
    plugin_name_.c_str(), corridor_half_width_.load(), xy_goal_tolerance_.load());
}

void EndGateGoalChecker::reset()
{
}

bool EndGateGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & /*velocity*/)
{
  const auto & q = goal_pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  const bool have_direction = std::isfinite(norm) && norm > 1e-6;
  double yaw = 0.0;
  if (have_direction) {
    const double x = q.x / norm;
    const double y = q.y / norm;
    const double z = q.z / norm;
    const double w = q.w / norm;
    yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  } else if (clock_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 10000,
      "EndGateGoalChecker %s: goal orientation is not a usable quaternion; "
      "only the xy_goal_tolerance radius applies", plugin_name_.c_str());
  }

  const EndGateResult r = evaluateEndGate(
    query_pose.position.x, query_pose.position.y,
    goal_pose.position.x, goal_pose.position.y, yaw, have_direction,
    corridor_half_width_.load(), xy_goal_tolerance_.load());
  if (r == EndGateResult::kPastGate) {
    RCLCPP_INFO(
      logger_, "EndGateGoalChecker %s: reached by crossing the end gate at %.1f, %.1f "
      "(goal %.1f, %.1f)", plugin_name_.c_str(), query_pose.position.x, query_pose.position.y,
      goal_pose.position.x, goal_pose.position.y);
  }
  return r != EndGateResult::kNotReached;
}

#if MARINE_NAV_NAV2_AFTER_JAZZY
bool EndGateGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity,
  const nav_msgs::msg::Path & /*transformed_global_plan*/)
{
  return isGoalReached(query_pose, goal_pose, velocity);
}

bool EndGateGoalChecker::isGoalXYReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity,
  const nav_msgs::msg::Path & /*transformed_global_plan*/)
{
  return isGoalReached(query_pose, goal_pose, velocity);
}

bool EndGateGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance,
  geometry_msgs::msg::Twist & vel_tolerance,
  double & path_length_tolerance)
{
  path_length_tolerance = std::numeric_limits<double>::lowest();
  return getTolerances(pose_tolerance, vel_tolerance);
}
#endif

bool EndGateGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance,
  geometry_msgs::msg::Twist & vel_tolerance)
{
  const double invalid = std::numeric_limits<double>::lowest();
  const double xy = xy_goal_tolerance_.load();
  pose_tolerance.position.x = xy;
  pose_tolerance.position.y = xy;
  pose_tolerance.position.z = invalid;
  pose_tolerance.orientation.x = invalid;
  pose_tolerance.orientation.y = invalid;
  pose_tolerance.orientation.z = invalid;
  pose_tolerance.orientation.w = invalid;
  vel_tolerance.linear.x = invalid;
  vel_tolerance.linear.y = invalid;
  vel_tolerance.linear.z = invalid;
  vel_tolerance.angular.x = invalid;
  vel_tolerance.angular.y = invalid;
  vel_tolerance.angular.z = invalid;
  return true;
}

}  // namespace marine_nav_crabbing_path_follower

PLUGINLIB_EXPORT_CLASS(
  marine_nav_crabbing_path_follower::EndGateGoalChecker, nav2_core::GoalChecker)
