#ifndef MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_GOAL_CHECKER_HPP_
#define MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_GOAL_CHECKER_HPP_

#include <atomic>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace marine_nav_crabbing_path_follower
{

// nav2_core::GoalChecker for the end of a straight survey line, MOOS
// "slip radius" style (see end_gate.hpp): the goal is reached inside
// <name>.xy_goal_tolerance of the goal pose, or once the boat crosses the
// perpendicular through the goal pose inside <name>.corridor_half_width of the
// line. The gate direction is the goal pose's yaw: the GoalChecker interface
// sees only (query_pose, goal_pose, velocity), never the path.
//
// Preconditions, by design (it cannot check them):
//   - the goal pose's orientation points along the line at its end.
//     mission_manager sets it for CAMP TrackLines (camp_interface.alignPoses);
//     the behavior tree passes task poses through unchanged.
//   - the line is a single straight segment, or at least no earlier part of
//     the path passes through the corridor beyond the gate. A multi-leg or
//     closed pattern (racetrack, expanding box) can satisfy the gate on an
//     earlier leg and end the line early; do not select this checker for
//     those.
// A degenerate (zero) orientation quaternion disables the gate (radius only).
//
// Stateless and side-effect free: isGoalReached may be called any number of
// times. Both parameters are live (ros2 param set), validated finite in [0, 1000].
class EndGateGoalChecker : public nav2_core::GoalChecker
{
public:
  EndGateGoalChecker() = default;
  ~EndGateGoalChecker() override = default;

  void initialize(
    const marine_nav_utilities::nav2_compat::PluginNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void reset() override;
#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Nav2 after Jazzy passes the path handler's transformed plan; the gate
  // does not use it (it is defined by the goal pose alone, as on Jazzy).
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity,
    const nav_msgs::msg::Path & transformed_global_plan) override;
  // The gate never looks at the boat's heading, so the XY-only test is the
  // same test.
  bool isGoalXYReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity,
    const nav_msgs::msg::Path & transformed_global_plan) override;
  // path_length_tolerance is not measured: numeric_limits<double>::lowest().
  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance,
    double & path_length_tolerance) override;

  // Jazzy's entry points, kept (not virtual here) for the tests.
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity);
  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance);
#else
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;
  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;
#endif

  double corridorHalfWidth() const {return corridor_half_width_.load();}
  double xyGoalTolerance() const {return xy_goal_tolerance_.load();}

private:
  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("EndGateGoalChecker")};
  rclcpp::Clock::SharedPtr clock_;
  // Written by the parameter callback (executor thread), read by the
  // controller thread in isGoalReached: atomic.
  std::atomic<double> corridor_half_width_{20.0};
  std::atomic<double> xy_goal_tolerance_{5.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_cb_handle_;
};

}  // namespace marine_nav_crabbing_path_follower

#endif  // MARINE_NAV_CRABBING_PATH_FOLLOWER__END_GATE_GOAL_CHECKER_HPP_
