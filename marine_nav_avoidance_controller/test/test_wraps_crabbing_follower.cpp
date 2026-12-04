// The avoidance decorator wrapping the real CrabbingPathFollower, loaded by
// pluginlib exactly as the controller_server configures it
// (`<name>.primary_controller`), past the end of the path.
//
// The decorator re-issues setPlan to its primary every control cycle: the
// nominal path when the corridor is clear, a dense station-resampled reshape
// (2 m stations) when it deviates. Past the end of the path the follower can
// steer back to the final pose instead of commanding zero (2026-10-22, the
// survey lead-in overshoot; off by default, so these tests set
// past_end_speed_factor to its field value 0.5); these tests check that the per-cycle re-issue, in
// either representation, neither resets that nor stops it, and that the
// follower still follows the line again once the boat is back alongside.
//
// The costmap sampling is scripted (reshapeAroundObstacles is overridden), so
// no costmap is needed; the reshape is built with the decorator's own
// resampleStations.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/buffer.h"

#include "marine_nav_avoidance_controller/avoidance_controller.h"
#include "marine_nav_utilities/corridor_solver.h"

using marine_nav_utilities::nav2_compat::PluginNode;

namespace
{

constexpr char kName[] = "FollowPath";

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcppEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

// Costmap2DROS stand-in: the follower only asks it for the global frame, and
// the scripted decorator below never samples it.
class FrameOnlyCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  FrameOnlyCostmap()
  : nav2_costmap_2d::Costmap2DROS("wrap_test_costmap")
  {
    global_frame_ = "map";
  }
};

enum class Reshape {kNominal, kDense};

// The real decorator (configure loads the primary through pluginlib), with the
// costmap corridor solve replaced by a script: the nominal path, or the dense
// 2 m station resample the real reshape hands its primary (zero offsets: the
// same line in its other representation), flagged as deviating.
class ScriptedAvoidance : public marine_nav_avoidance_controller::AvoidanceController
{
public:
  Reshape reshape = Reshape::kNominal;
  int reshapes = 0;

protected:
  nav_msgs::msg::Path reshapeAroundObstacles(const geometry_msgs::msg::PoseStamped &) override
  {
    ++reshapes;
    if (reshape == Reshape::kNominal) {
      was_avoiding_ = false;
      return nominal_plan_;
    }
    was_avoiding_ = true;
    nav_msgs::msg::Path out;
    out.header.frame_id = nominal_plan_.header.frame_id;
    for (const auto & s : marine_nav_utilities::resampleStations(nominal_plan_.poses, 2.0)) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = out.header.frame_id;
      p.pose.position.x = s.x;
      p.pose.position.y = s.y;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, s.yaw);
      p.pose.orientation.x = q.x();
      p.pose.orientation.y = q.y();
      p.pose.orientation.z = q.z();
      p.pose.orientation.w = q.w();
      out.poses.push_back(p);
    }
    return out;
  }
};

nav_msgs::msg::Path line(std::vector<std::pair<double, double>> points)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & xy : points) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = xy.first;
    p.pose.position.y = xy.second;
    p.pose.orientation.w = 1.0;
    path.poses.push_back(p);
  }
  return path;
}

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

struct Boat
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double speed = 0.0;
};

}  // namespace

class WrapsCrabbingFollowerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    // The demo's follower profile (marine_simulation demo_nav.py over Ben's
    // vrx_project11 nav2_params), plus past-end steering at its field value
    // (0.5; the default is 0). Stall detection is off here: it runs on the
    // wall clock and these loops run on simulated stamps; the follower's own
    // tests cover its interplay with past-end steering.
    options.parameter_overrides(
    {
      rclcpp::Parameter(
        "FollowPath.primary_controller",
        std::string("marine_nav_crabbing_path_follower::CrabbingPathFollower")),
      rclcpp::Parameter("FollowPath.marine_control.namespace", std::string("FollowPath_inner")),
      rclcpp::Parameter("FollowPath.default_speed", 10.0),
      rclcpp::Parameter("FollowPath.lookahead_time", 2.0),
      rclcpp::Parameter("FollowPath.lookahead_min_distance", 10.0),
      rclcpp::Parameter("FollowPath.turn_speed_curvature_min_radius", 60.0),
      rclcpp::Parameter("FollowPath.max_yaw_rate", 0.52),
      rclcpp::Parameter("FollowPath.pid.p", -6.0),
      rclcpp::Parameter("FollowPath.pid.i", -0.5),
      rclcpp::Parameter("FollowPath.pid.d", -0.6),
      rclcpp::Parameter("FollowPath.pid.gain_ref_speed", 2.75),
      rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5),
      rclcpp::Parameter("FollowPath.stall.enabled", false),
    });
    node_ = std::make_shared<PluginNode>("ctrl_srv", options);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped anchor;
    anchor.header.frame_id = "map";
    anchor.child_frame_id = "anchor";
    anchor.transform.rotation.w = 1.0;
    tf_->setTransform(anchor, "test", true);
    costmap_ = std::make_shared<FrameOnlyCostmap>();
    decorator_.configure(node_, kName, tf_, costmap_);
    decorator_.activate();
  }

  void TearDown() override
  {
    decorator_.deactivate();
    decorator_.cleanup();
  }

  geometry_msgs::msg::TwistStamped command(const Boat & boat, double t_s)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = rclcpp::Time(static_cast<int64_t>((1000.0 + t_s) * 1e9));
    pose.pose.position.x = boat.x;
    pose.pose.position.y = boat.y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, boat.yaw);
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    return decorator_.computeVelocityCommands(pose, geometry_msgs::msg::Twist(), nullptr);
  }

  // Close the decorated follower around a unicycle (0.52 rad/s turn-rate
  // limit, 3 s speed lag) at 5 Hz until the boat is within 10 m of `end`.
  // Returns the time it took, or -1; `min_speed` gets the smallest command.
  double converge(Boat boat, double end_x, double end_y, double & min_speed)
  {
    min_speed = 1e9;
    for (double t = 0.0; t <= 120.0; t += 0.2) {
      if (std::hypot(boat.x - end_x, boat.y - end_y) <= 10.0) {
        return t;
      }
      const auto cmd = command(boat, t);
      min_speed = std::min(min_speed, std::hypot(cmd.twist.linear.x, cmd.twist.linear.y));
      for (int k = 0; k < 10; ++k) {
        const double dt = 0.02;
        boat.yaw = wrap(boat.yaw + std::clamp(cmd.twist.angular.z, -0.52, 0.52) * dt);
        boat.speed += (cmd.twist.linear.x - boat.speed) * dt / 3.0;
        boat.x += boat.speed * std::cos(boat.yaw) * dt;
        boat.y += boat.speed * std::sin(boat.yaw) * dt;
      }
    }
    return -1.0;
  }

  PluginNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<FrameOnlyCostmap> costmap_;
  ScriptedAvoidance decorator_;
};

// Today's lead-in geometry under the decorator: a transit north, the boat out
// of the U-turn past its end, 25 m short of the next line's start along that
// line, heading west down it. Every cycle the decorator re-issues the plan;
// the command stays non-zero, on the bearing to the end, at the reduced speed.
TEST_F(WrapsCrabbingFollowerTest, LeadInOvershootSteersToTheEndUnderEveryReissue)
{
  for (const Reshape reshape : {Reshape::kNominal, Reshape::kDense}) {
    decorator_.reshape = reshape;
    decorator_.setPlan(line({{0.0, 0.0}, {0.0, 60.0}}));
    Boat boat;
    boat.x = 25.0;
    boat.y = 61.0;
    boat.yaw = M_PI;
    const double error = wrap(std::atan2(60.0 - 61.0, 0.0 - 25.0) - boat.yaw);
    for (int cycle = 0; cycle < 5; ++cycle) {
      const auto cmd = command(boat, 0.2 * cycle);
      EXPECT_NEAR(cmd.twist.angular.z, error, 1e-6) << "cycle " << cycle;
      EXPECT_NEAR(cmd.twist.linear.x, 10.0 * 0.5 * std::cos(error), 1e-6) << "cycle " << cycle;
    }
    // Heading north, the end abeam to port: the floor speed, a port turn.
    boat.yaw = M_PI / 2.0;
    const auto turning = command(boat, 1.2);
    EXPECT_NEAR(turning.twist.angular.z, 0.52, 1e-9);
    EXPECT_NEAR(turning.twist.linear.x, 10.0 * 0.25, 1e-6);
  }
  EXPECT_GT(decorator_.reshapes, 0);
}

// Closed loop at 10 m/s under each re-issue: the boat turns back and reaches
// the 10 m radius, never commanded zero on the way.
TEST_F(WrapsCrabbingFollowerTest, ClosedLoopLeadInOvershootConvergesUnderEveryReissue)
{
  for (const Reshape reshape : {Reshape::kNominal, Reshape::kDense}) {
    decorator_.reshape = reshape;
    decorator_.setPlan(line({{0.0, 0.0}, {0.0, 60.0}}));
    Boat boat;
    boat.x = 25.0;
    boat.y = 62.0;
    boat.yaw = M_PI / 2.0;  // heading away, north, at full speed
    boat.speed = 10.0;
    double min_speed = 0.0;
    const double t = converge(boat, 0.0, 60.0, min_speed);
    EXPECT_GE(t, 0.0) << (reshape == Reshape::kDense ? "dense" : "nominal");
    EXPECT_LT(t, 60.0);
    EXPECT_GT(min_speed, 0.05);
  }
}

// Non-latching under the decorator: past the end it steers to the end; back
// alongside the line it follows the line again (the full path speed).
TEST_F(WrapsCrabbingFollowerTest, DriftingBackAlongsideFollowsTheLineAgain)
{
  for (const Reshape reshape : {Reshape::kNominal, Reshape::kDense}) {
    decorator_.reshape = reshape;
    decorator_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
    Boat boat;
    boat.x = 50.0;
    EXPECT_GE(command(boat, 0.0).twist.linear.x, 10.0 - 1e-6);
    boat.x = 110.0;
    boat.y = 5.0;
    const auto past = command(boat, 0.2);
    EXPECT_NEAR(past.twist.linear.x, 10.0 * 0.25, 1e-6);  // the end is behind
    EXPECT_LT(past.twist.angular.z, 0.0);  // to starboard
    boat.x = 90.0;
    const auto back = command(boat, 0.4);
    EXPECT_GE(back.twist.linear.x, 10.0 - 1e-6);
  }
}
