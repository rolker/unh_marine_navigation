#include "marine_nav_behaviors/hover.h"
#include "marine_nav_behaviors/hover_heading.h"
#include "marine_nav_behaviors/hover_speed.h"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_compat = marine_nav_utilities::nav2_compat;

namespace marine_nav_behaviors
{
Hover::Hover()
: TimedBehavior<HoverAction>()
{
}

void Hover::onConfigure()
{
  auto node = node_.lock();

  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".minimum_radius", rclcpp::ParameterValue(minimum_radius_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".maximum_radius", rclcpp::ParameterValue(maximum_radius_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".minimum_speed", rclcpp::ParameterValue(minimum_speed_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".maximum_speed", rclcpp::ParameterValue(maximum_speed_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".maximum_rotation_speed", rclcpp::ParameterValue(maximum_rotation_speed_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".point_at_target", rclcpp::ParameterValue(point_at_target_));
  nav2_compat::declare_parameter_if_not_declared(
    node, behavior_name_+".generate_visualization", rclcpp::ParameterValue(generate_visualization_));

  // The behavior_server's transform_tolerance (seconds; default 0.1). Jazzy's
  // TimedBehavior read it into a member; Nav2 after Jazzy dropped that member
  // (its own pose lookups use a staleness threshold), so Hover reads the same
  // parameter itself. Declared if absent so a bare node (the tests) works.
  nav2_compat::declare_parameter_if_not_declared(
    node, "transform_tolerance", rclcpp::ParameterValue(transform_tolerance_s_));
  node->get_parameter("transform_tolerance", transform_tolerance_s_);

  // Create the visualization publisher eagerly here, at lifecycle configure —
  // NOT lazily on the first hover. The behavior_server is configured early in
  // bringup, so the publisher endpoint exists before operator clients (CAMP,
  // rviz) subscribe to <ns>/hover_visualization. Creating it lazily at the
  // first hover meant the writer appeared long after those subscribers had
  // already attached to a publisher-less topic; on FastDDS that late, mid-run
  // create+activate loses the discovery match for the already-attached reader,
  // so markers never render until the client re-subscribes (CAMP restart). #42
  // stopped the publisher being re-created every hover (churn -> transient
  // "more than one type associated"); this moves the single create to configure
  // so there is no late-join race at all. For #48.
  node->get_parameter(behavior_name_+".generate_visualization", generate_visualization_);
  if(generate_visualization_ && !visualization_publisher_)
  {
    visualization_publisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      behavior_name_+"_visualization", 1);
    visualization_publisher_->on_activate();
  }
}

void Hover::onCleanup()
{
  // Tear down the visualization publisher on the matching lifecycle transition
  // so a configure->cleanup->configure cycle re-creates it cleanly (mirrors the
  // create in onConfigure).
  if(visualization_publisher_)
  {
    visualization_publisher_->on_deactivate();
    visualization_publisher_.reset();
  }
}

nav2_behaviors::ResultStatus Hover::onRun(const std::shared_ptr<const HoverAction::Goal> goal)
{
  auto node = node_.lock();
  node->get_parameter(behavior_name_+".minimum_radius", minimum_radius_);
  node->get_parameter(behavior_name_+".maximum_radius", maximum_radius_);
  node->get_parameter(behavior_name_+".minimum_speed", minimum_speed_);
  node->get_parameter(behavior_name_+".maximum_speed", maximum_speed_);
  node->get_parameter(behavior_name_+".maximum_rotation_speed", maximum_rotation_speed_);
  // generate_visualization is intentionally NOT re-read here: the publisher is
  // created once at onConfigure (see #48), so this is a configure-time setting.
  // Re-reading it could flip generate_visualization_ true at runtime with no
  // publisher behind it; publish_visualization guards on the publisher anyway.

  if(goal->maximum_radius > 0.0)
  {
    maximum_radius_ = goal->maximum_radius;
  }
  if(goal->minimum_radius > 0.0)
  {
    minimum_radius_ = goal->minimum_radius;
  }
  if(goal->maximum_speed > 0.0)
  {
    maximum_speed_ = goal->maximum_speed;
  }

  // computeHoverSpeed needs 0 <= minimum_radius < maximum_radius (it divides by
  // their span and by minimum_radius). Outside that it safely commands zero
  // forward speed, but surface the misconfiguration so it doesn't look like the
  // boat is silently refusing to drive to station.
  if (maximum_radius_ <= minimum_radius_ || minimum_radius_ < 0.0)
  {
    RCLCPP_WARN(
      this->logger_,
      "Hover: invalid radii (minimum_radius=%.3f, maximum_radius=%.3f); expected "
      "0 <= minimum_radius < maximum_radius. Forward speed held at zero until reconfigured.",
      minimum_radius_, maximum_radius_);
  }

  // An empty target frame_id is the sentinel for "hold the current pose"
  // (pre-target behavior). A set frame_id holds the supplied pose — e.g. the
  // momentum-projected stop point from PredictStoppingPose.
  if (!goal->target.header.frame_id.empty())
  {
    target_pose_ = goal->target;
  }
  else if (!nav2_util::getCurrentPose(
    target_pose_, *this->tf_, this->local_frame_, this->robot_base_frame_,
    transform_tolerance_s_))
  {
    RCLCPP_ERROR(this->logger_, "Initial robot pose is not available.");
    return nav2_behaviors::ResultStatus{nav2_behaviors::Status::FAILED, HoverAction::Result::TF_ERROR};
  }

  return nav2_behaviors::ResultStatus{nav2_behaviors::Status::SUCCEEDED};
}

nav2_behaviors::ResultStatus Hover::onCycleUpdate()
{
  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(
      current_pose, *tf_, local_frame_, robot_base_frame_,
      transform_tolerance_s_))
  {
    RCLCPP_ERROR(logger_, "Current robot pose is not available.");
    return nav2_behaviors::ResultStatus{nav2_behaviors::Status::FAILED, HoverAction::Result::TF_ERROR};
  }

  // The hold target may be expressed in any frame (e.g. odom from
  // PredictStoppingPose, or map for a geo-referenced station). Transform it
  // into local_frame_ every cycle — keeping target_pose_ in its original frame
  // — so a target held in a drifting frame keeps tracking that frame rather
  // than being frozen at engagement. No-op copy when frames already match.
  geometry_msgs::msg::PoseStamped target_local = target_pose_;
  if (target_pose_.header.frame_id != local_frame_)
  {
    // Resolve the hold point at the latest available transform (stamp 0), not
    // the target's engagement-time stamp. A station can be held for tens of
    // seconds — well past the TF buffer — so a fixed old stamp would fall out
    // of the cache and throw. Latest-time is also the correct semantics for
    // tracking a fixed point in a frame that drifts relative to local_frame_.
    geometry_msgs::msg::PoseStamped target_query = target_pose_;
    target_query.header.stamp.sec = 0;
    target_query.header.stamp.nanosec = 0;
    try
    {
      target_local = tf_->transform(
        target_query, local_frame_, tf2::durationFromSec(transform_tolerance_s_));
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_ERROR(
        logger_, "Hover: could not transform target into %s: %s",
        local_frame_.c_str(), ex.what());
      return nav2_behaviors::ResultStatus{nav2_behaviors::Status::FAILED, HoverAction::Result::TF_ERROR};
    }
  }

  double diff_x = target_local.pose.position.x - current_pose.pose.position.x;
  double diff_y = target_local.pose.position.y - current_pose.pose.position.y;
  double current_range = hypot(diff_x, diff_y);
  double current_bearing = atan2(diff_y, diff_x);

  geometry_msgs::msg::Pose2D pose2d;
  pose2d.x = current_pose.pose.position.x;
  pose2d.y = current_pose.pose.position.y;
  pose2d.theta = tf2::getYaw(current_pose.pose.orientation);

  auto steering_angle = current_bearing - pose2d.theta;
  if (steering_angle > M_PI)
    steering_angle -= 2.0 * M_PI;
  else if (steering_angle < -M_PI)
    steering_angle += 2.0 * M_PI;

  // Read the heading mode live so an operator can A/B it on the water with
  // `ros2 param set /<ns>/behavior_server hover.point_at_target {true,false}`.
  if (auto node = node_.lock())
  {
    node->get_parameter(behavior_name_ + ".point_at_target", point_at_target_);
  }

  // Default (point_at_target_ == true): always face the hold point. When false:
  // approach forward or in reverse, whichever needs less rotation (ArduPilot
  // LOIT_TYPE=0), spending less yaw thrust to hold station. The reverse choice
  // is carried by drive_sign and applied to linear.x last, so the speed-
  // magnitude logic below (including the v4 floor) is untouched and a negative
  // speed is not clobbered by std::max.
  const auto approach = chooseApproachHeading(steering_angle, point_at_target_);
  steering_angle = approach.steering_angle;
  const double drive_sign = approach.drive_sign;

  double steering_speed = (steering_angle/M_PI) * maximum_rotation_speed_;

  double steering_proportion = abs(steering_angle) / M_PI;

  // Field-tuned v4 speed-magnitude logic (range bands + heading taper + turn
  // floor) lives in computeHoverSpeed so it can be unit-tested without a ROS
  // fixture. The returned magnitude is multiplied by drive_sign below, so a
  // reverse approach negates it (including the inner-deadband back-off term).
  double current_target_speed = computeHoverSpeed(
    current_range, steering_proportion,
    minimum_radius_, maximum_radius_, minimum_speed_, maximum_speed_);

  auto cmd_vel = std::make_unique<geometry_msgs::msg::TwistStamped>();
  cmd_vel->header.stamp = this->clock_->now();
  cmd_vel->header.frame_id = this->robot_base_frame_;
  cmd_vel->twist.angular.z = steering_speed;
  cmd_vel->twist.linear.x = drive_sign * current_target_speed;

  RCLCPP_DEBUG_STREAM(logger_, "Hover: " << diff_x << ","  << diff_y << " range: " << current_range << " angle: " << steering_angle << "\tOutput cmd_vel: " << cmd_vel->twist.linear.x << " " << cmd_vel->twist.angular.z);

  // todo - collision avoidance
  vel_pub_->publish(std::move(cmd_vel));

  // Publisher is created at onConfigure when generate_visualization is set; the
  // null-check is defensive in case the param was disabled at configure time.
  if(generate_visualization_ && visualization_publisher_)
  {
    publish_visualization(current_pose.header.stamp);
  }

  return nav2_behaviors::ResultStatus{nav2_behaviors::Status::RUNNING};
}

void Hover::publish_visualization(rclcpp::Time time)
{
  if(last_visualization_publish_time_.nanoseconds() != 0 && (time-last_visualization_publish_time_).seconds() < 0.5)
    return;
  auto marker_array = std::make_unique<visualization_msgs::msg::MarkerArray>();
  const auto& target = target_pose_;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = target.header.frame_id;
  // go back a few milliseconds to try to avoid tf issues
  // marker.header.stamp = time-rclcpp::Duration::from_seconds(0.5);
  marker.header.stamp = time;
  marker.id = 0;
  marker.ns = behavior_name_;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.pose.position =  target.pose.position;
  marker.pose.orientation.w = 1.0;
  // Violet, not green, and more transparent: CAMP reserves red/green for the
  // plan's editable/locked state (waypoint.cpp), so the hover radius uses a
  // violet hue, dimmed so it doesn't dominate the chart underneath.
  marker.color.r = 0.6;
  marker.color.g = 0.2;
  marker.color.b = 0.8;
  marker.color.a = .35;
  marker.scale.x =  2.0*maximum_radius_;
  marker.scale.y = 2.0*maximum_radius_;
  marker.scale.z = 0.01;
  marker.lifetime = rclcpp::Duration::from_seconds(2.0);
  marker_array->markers.push_back(marker);

  visualization_msgs::msg::Marker inmarker;
  inmarker.header.frame_id = target.header.frame_id;
  inmarker.header.stamp = marker.header.stamp;
  inmarker.id = 1;
  inmarker.ns = behavior_name_;
  inmarker.action = visualization_msgs::msg::Marker::ADD;
  inmarker.type = visualization_msgs::msg::Marker::SPHERE;
  inmarker.pose.position =  target.pose.position;
  inmarker.pose.orientation.w = 1.0;
  inmarker.color.r = 0.7;
  inmarker.color.g = 0.3;
  inmarker.color.b = 0.9;
  inmarker.color.a = .35;  // violet (see outer marker), dimmed
  inmarker.scale.x =  2.0*minimum_radius_;
  inmarker.scale.y = 2.0*minimum_radius_;
  inmarker.scale.z = 0.01;
  inmarker.lifetime = rclcpp::Duration::from_seconds(2.0);
  marker_array->markers.push_back(inmarker);

  last_visualization_publish_time_ = time;

  visualization_publisher_->publish(std::move(marker_array));
}


} // namespace marine_nav_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(marine_nav_behaviors::Hover, nav2_core::Behavior)
