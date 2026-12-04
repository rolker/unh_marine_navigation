// Past the end of the path: with past_end_speed_factor above 0 the follower
// steers back to the final pose instead of commanding zero. The default is 0
// (the zero command) until unh_marine_navigation#122 is decided; these tests
// set the field value, 0.5.
//
// 2026-10-22 demo: survey lead-in transits (NavigateThroughWaypoints to a
// line's first pose, judged by a 10 m xy goal tolerance) overshot their end in
// the U-turn onto the next line, 60 m to the side, at 10 m/s on a 35 m hull
// that skids. Past the end of the last segment the follower commanded zero, the
// goal checker never accepted the boat, the stall monitor's rule 2 aborted the
// goal after 5 s and the line was marked failed. Now, past the end, the
// follower drives to the final pose (path_geometry.hpp pastEndSteering) at a
// reduced speed until the goal checker accepts it; a boat that circles without
// closing on it still trips stall rule 1.
//
// Three layers of test:
//   - the pure steering law (pastEndSpeedFraction / pastEndSteering) and the
//     distance-to-go metric the stall monitor uses past the end;
//   - the real CrabbingPathFollower on a bare LifecycleNode, one cycle at a
//     time (today's lead-in geometry);
//   - the real follower closed around a kinematic boat (a unicycle with a
//     turn-rate limit and a first-order speed lag), at the demo's 10 m/s and an
//     echoboat's 2 m/s, with a StallMonitor fed the simulated time and the
//     follower's own distance to go.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/buffer.h"

#include "marine_nav_crabbing_path_follower/crabbing_path_follower.h"
#include "marine_nav_crabbing_path_follower/path_geometry.hpp"
#include "marine_nav_crabbing_path_follower/stall_monitor.hpp"

using marine_nav_utilities::nav2_compat::PluginNode;
using marine_nav_crabbing_path_follower::distanceToGo;
using marine_nav_crabbing_path_follower::pastEndSpeedFraction;
using marine_nav_crabbing_path_follower::pastEndSteering;
using marine_nav_crabbing_path_follower::PastEndSteering;
using marine_nav_crabbing_path_follower::scanForward;
using marine_nav_crabbing_path_follower::StallConfig;
using marine_nav_crabbing_path_follower::StallInput;
using marine_nav_crabbing_path_follower::StallMonitor;
using marine_nav_crabbing_path_follower::StallRule;
using marine_nav_crabbing_path_follower::StallVerdict;

namespace
{

constexpr char kName[] = "FollowPath";
constexpr double kDeg = M_PI / 180.0;

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcppEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

geometry_msgs::msg::Point at(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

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

}  // namespace

// ---------------------------------------------------------------------------
// The pure steering law.
// ---------------------------------------------------------------------------

TEST(PastEndSpeedFraction, FullFactorPointingAtTheEndAndTheFloorAbeamOrBehind)
{
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(0.0, 0.5, 0.25), 0.5);
  EXPECT_NEAR(pastEndSpeedFraction(60.0 * kDeg, 0.5, 0.25), 0.25, 1e-12);
  EXPECT_NEAR(pastEndSpeedFraction(30.0 * kDeg, 0.5, 0.25), 0.5 * std::cos(30.0 * kDeg), 1e-12);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(90.0 * kDeg, 0.5, 0.25), 0.25);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(M_PI, 0.5, 0.25), 0.25);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(-M_PI, 0.5, 0.25), 0.25);
  // Symmetric in the turn direction.
  EXPECT_DOUBLE_EQ(
    pastEndSpeedFraction(-20.0 * kDeg, 0.5, 0.25), pastEndSpeedFraction(20.0 * kDeg, 0.5, 0.25));
}

TEST(PastEndSpeedFraction, ZeroFactorIsTheZeroCommandAndTheFloorNeverExceedsTheFactor)
{
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(0.0, 0.0, 0.25), 0.0);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(M_PI, 0.0, 0.25), 0.0);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(0.0, -1.0, 0.25), 0.0);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(0.0, std::nan(""), 0.25), 0.0);
  // A floor above the factor is capped at the factor: never faster when turning.
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(M_PI, 0.2, 0.6), 0.2);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(0.0, 0.2, 0.6), 0.2);
  // A non-finite heading error falls to the floor, not to NaN.
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(std::nan(""), 0.5, 0.25), 0.25);
  EXPECT_DOUBLE_EQ(pastEndSpeedFraction(M_PI, 0.5, std::nan("")), 0.0);
}

TEST(PastEndSteering, BearsOnTheFinalPoseFromAnyDirection)
{
  // Last segment (0,0) -> (100,0); the boat past the end.
  const PastEndSteering s = pastEndSteering(at(120.0, 30.0), 0.0, at(0.0, 0.0), at(100.0, 0.0),
    0.5, 0.25);
  EXPECT_NEAR(s.distance, std::hypot(20.0, 30.0), 1e-9);
  EXPECT_NEAR(s.bearing, std::atan2(-30.0, -20.0), 1e-12);
  EXPECT_NEAR(s.heading_error, wrap(std::atan2(-30.0, -20.0)), 1e-12);
  EXPECT_DOUBLE_EQ(s.speed_fraction, 0.25);  // the end is behind

  // Pointing straight at it.
  const double b = std::atan2(-30.0, -20.0);
  const PastEndSteering on = pastEndSteering(at(120.0, 30.0), b, at(0.0, 0.0),
    at(100.0, 0.0), 0.5, 0.25);
  EXPECT_NEAR(on.heading_error, 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(on.speed_fraction, 0.5);

  // The heading error is wrapped (yaw 350 deg, bearing 10 deg: +20 deg).
  const PastEndSteering w = pastEndSteering(
    at(0.0, 0.0), 350.0 * kDeg, at(-100.0, 0.0), at(std::cos(10.0 * kDeg), std::sin(10.0 * kDeg)),
    0.5, 0.25);
  EXPECT_NEAR(w.heading_error, 20.0 * kDeg, 1e-9);
}

TEST(PastEndSteering, OnTheFinalPoseItSteersTheLastSegmentAzimuth)
{
  const PastEndSteering s = pastEndSteering(at(100.0, 0.0), 0.3, at(0.0, 0.0), at(100.0, 0.0),
    0.5, 0.25);
  EXPECT_NEAR(s.distance, 0.0, 1e-12);
  EXPECT_NEAR(s.bearing, 0.0, 1e-12);
  EXPECT_NEAR(s.heading_error, -0.3, 1e-12);
  EXPECT_TRUE(std::isfinite(s.speed_fraction));
  // Degenerate last segment too: hold the vehicle's yaw.
  const PastEndSteering d = pastEndSteering(at(5.0, 5.0), 0.7, at(5.0, 5.0), at(5.0, 5.0),
    0.5, 0.25);
  EXPECT_NEAR(d.bearing, 0.7, 1e-12);
  EXPECT_NEAR(d.heading_error, 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(d.speed_fraction, 0.5);
}

// The stall monitor's metric past the end is the straight distance to the
// final pose: it shrinks on an approach and stays put on an orbit around the
// final pose, so rule 1 tells the two apart.
TEST(PastEndDistanceToGo, ShrinksOnAnApproachAndHoldsOnAnOrbit)
{
  const auto path = line({{0.0, 0.0}, {100.0, 0.0}});
  const auto & poses = path.poses;
  // Approach from beyond the end along the bearing: monotonic decrease.
  double prev = 1e9;
  for (double r = 60.0; r >= 1.0; r -= 1.0) {
    const auto p = at(100.0 + r * std::cos(0.6), r * std::sin(0.6));
    const auto scan = scanForward(poses, 0, p);
    ASSERT_TRUE(scan.done);
    const double d = distanceToGo(poses, scan.segment, p);
    EXPECT_LT(d, prev);
    EXPECT_NEAR(d, r, 1e-9);
    prev = d;
  }
  // An orbit of radius 30 m around the final pose, on the past-end side: the
  // metric is the radius at every point.
  for (double a = -80.0; a <= 80.0; a += 5.0) {
    const auto p = at(100.0 + 30.0 * std::cos(a * kDeg), 30.0 * std::sin(a * kDeg));
    const auto scan = scanForward(poses, 0, p);
    ASSERT_TRUE(scan.done);
    EXPECT_NEAR(distanceToGo(poses, scan.segment, p), 30.0, 1e-9);
  }
  // The half of the orbit alongside the line measures cross-track plus the
  // remaining arc, never less than the radius: no false progress there either.
  for (double a = 95.0; a <= 265.0; a += 5.0) {
    const auto p = at(100.0 + 30.0 * std::cos(a * kDeg), 30.0 * std::sin(a * kDeg));
    const auto scan = scanForward(poses, 0, p);
    ASSERT_FALSE(scan.done);
    EXPECT_GE(distanceToGo(poses, scan.segment, p), 30.0 - 1e-9);
  }
}

// ---------------------------------------------------------------------------
// The real follower on a bare LifecycleNode.
// ---------------------------------------------------------------------------

namespace
{

// Costmap2DROS stand-in: the follower only asks it for the global frame.
class FrameOnlyCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  FrameOnlyCostmap()
  : nav2_costmap_2d::Costmap2DROS("past_end_test_costmap")
  {
    global_frame_ = "map";
  }
};

// The follower with its cursor and per-cycle distance to go visible.
class TestFollower : public marine_nav_crabbing_path_follower::CrabbingPathFollower
{
public:
  int cursor() const {return current_segment_;}
  double distanceToGoThisCycle() const {return cycle_distance_to_go_;}
};

// A kinematic boat: a unicycle with a turn-rate limit and a first-order speed
// lag. No sideslip and no current: the point is the follower's geometry.
struct Boat
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double speed = 0.0;
};

struct BoatModel
{
  double max_turn_rate = 0.52;  // rad/s
  double speed_time_constant = 3.0;  // s
};

struct SimResult
{
  bool reached = false;          ///< came within the goal tolerance of the final pose
  double reached_time_s = -1.0;  ///< the first time it did
  double time_s = 0.0;           ///< when it did (or the end of the run)
  double min_command_speed = 1e9;
  int past_end_cycles = 0;       ///< cycles the follower spent past the end
  StallVerdict verdict;          ///< the first verdict of the sim-time stall monitor
  double verdict_time_s = -1.0;
  double final_distance = 0.0;
  double best_distance = 1e9;    ///< closest approach to the final pose
  int nonfinite_distance_cycles = 0;  ///< cycles whose distance to go was NaN/Inf
};

// Platform profiles: the follower parameters that matter for the closed loop.
// The demo's are marine_simulation demo_nav.py's FollowPath delta over Ben's
// vrx_project11 nav2_params; the echoboat's are echoboat_project11's
// nav2_params.base.yaml, plus past-end steering at its field value
// (past_end_speed_factor 0.5; the default is 0, the zero command, until
// unh_marine_navigation#122 is decided). Stall detection is on in the follower
// (stall.enabled true): the follower computes the distance to go
// (distanceToGoThisCycle) only with it on, and the tests feed that distance to
// their own StallMonitor on the simulated time. The follower's own monitor
// runs on the node's clock, the wall clock here, and a simulation finishes in
// well under a second, so it never reaches its 30 s progress window or its 5 s
// zero-command timeout: only the sim-time monitor gives verdicts. Every cycle
// checks that the distance is finite (nonfinite_distance_cycles), so a NaN
// distance, which the monitor takes as no information, cannot make a "no
// verdict" case pass vacuously.
std::vector<rclcpp::Parameter> demoProfile()
{
  return {
    rclcpp::Parameter("FollowPath.default_speed", 10.0),
    rclcpp::Parameter("FollowPath.lookahead_time", 2.0),
    rclcpp::Parameter("FollowPath.lookahead_min_distance", 10.0),
    rclcpp::Parameter("FollowPath.turn_speed_curvature_min_radius", 60.0),
    rclcpp::Parameter("FollowPath.turn_speed_min_factor", 0.3),
    rclcpp::Parameter("FollowPath.max_yaw_rate", 0.52),
    rclcpp::Parameter("FollowPath.pid.p", -6.0),
    rclcpp::Parameter("FollowPath.pid.i", -0.5),
    rclcpp::Parameter("FollowPath.pid.d", -0.6),
    rclcpp::Parameter("FollowPath.pid.gain_ref_speed", 2.75),
    rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5),
    rclcpp::Parameter("FollowPath.stall.enabled", true),
  };
}

std::vector<rclcpp::Parameter> echoboatProfile()
{
  return {
    rclcpp::Parameter("FollowPath.default_speed", 2.0),
    rclcpp::Parameter("FollowPath.pid.p", -20.0),
    rclcpp::Parameter("FollowPath.pid.i", -0.5),
    rclcpp::Parameter("FollowPath.pid.d", -0.6),
    rclcpp::Parameter("FollowPath.pid.i_clamp_max", 30.0),
    rclcpp::Parameter("FollowPath.pid.i_clamp_min", -30.0),
    rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5),
    rclcpp::Parameter("FollowPath.stall.enabled", true),
  };
}

class PastEndFollowerTest : public ::testing::Test
{
protected:
  void bringUp(const std::vector<rclcpp::Parameter> & overrides)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    node_ = std::make_shared<PluginNode>("ctrl_srv", options);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped anchor;
    anchor.header.frame_id = "map";
    anchor.child_frame_id = "anchor";
    anchor.transform.rotation.w = 1.0;
    tf_->setTransform(anchor, "test", true);
    costmap_ = std::make_shared<FrameOnlyCostmap>();
    follower_.configure(node_, kName, tf_, costmap_);
    follower_.activate();
    up_ = true;
  }

  void TearDown() override
  {
    if (up_) {
      follower_.deactivate();
      follower_.cleanup();
    }
  }

  static geometry_msgs::msg::PoseStamped poseOf(const Boat & boat, double t_s)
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
    return pose;
  }

  geometry_msgs::msg::TwistStamped command(const Boat & boat, double t_s = 0.0)
  {
    return follower_.computeVelocityCommands(
      poseOf(boat, t_s), geometry_msgs::msg::Twist(), nullptr);
  }

  // Close the follower around the boat at `rate_hz` for at most `t_max_s`,
  // stopping when the boat is within `tolerance_m` of the final pose (the
  // general goal checker's xy test). A StallMonitor with the default
  // thresholds runs on the simulated time with the follower's distance to go.
  // `reissue` (optional) is called before every cycle, like the avoidance
  // decorator's per-cycle setPlan.
  SimResult simulate(
    Boat boat, const BoatModel & model, const geometry_msgs::msg::Point & end,
    double tolerance_m, double t_max_s, bool stop_on_reach = true, double rate_hz = 5.0)
  {
    SimResult r;
    StallMonitor monitor;
    const StallConfig config;  // the defaults: 30 s window, 10 m, 5 s zero command
    const double period = 1.0 / rate_hz;
    const int substeps = 10;
    double t = 0.0;
    for (; t <= t_max_s; t += period) {
      const double d_end = std::hypot(boat.x - end.x, boat.y - end.y);
      r.best_distance = std::min(r.best_distance, d_end);
      if (d_end <= tolerance_m) {
        if (!r.reached) {
          r.reached_time_s = t;
        }
        r.reached = true;
        if (stop_on_reach) {
          break;
        }
      }
      const auto cmd = command(boat, t);
      const double v_cmd = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);
      r.min_command_speed = std::min(r.min_command_speed, v_cmd);
      if (follower_.cursor() == static_cast<int>(plan_size_) - 1) {
        ++r.past_end_cycles;
      }
      if (!std::isfinite(follower_.distanceToGoThisCycle())) {
        ++r.nonfinite_distance_cycles;
      }
      StallInput in;
      in.now_s = t;
      in.distance_to_go_m = follower_.distanceToGoThisCycle();
      in.command_speed = v_cmd;
      in.at_goal = d_end <= tolerance_m;
      const StallVerdict v = monitor.update(in, config);
      if (v.stalled() && r.verdict_time_s < 0.0) {
        r.verdict = v;
        r.verdict_time_s = t;
      }
      const double dt = period / substeps;
      for (int k = 0; k < substeps; ++k) {
        const double w = std::clamp(cmd.twist.angular.z, -model.max_turn_rate,
            model.max_turn_rate);
        boat.yaw = wrap(boat.yaw + w * dt);
        boat.speed += (cmd.twist.linear.x - boat.speed) * dt / model.speed_time_constant;
        boat.x += boat.speed * std::cos(boat.yaw) * dt;
        boat.y += boat.speed * std::sin(boat.yaw) * dt;
      }
    }
    r.time_s = t;
    r.final_distance = std::hypot(boat.x - end.x, boat.y - end.y);
    // The sim-time monitor saw a real distance on every cycle.
    EXPECT_EQ(r.nonfinite_distance_cycles, 0) << "distance to go NaN/Inf: is stall.enabled on?";
    return r;
  }

  void setPlan(const nav_msgs::msg::Path & path)
  {
    plan_size_ = path.poses.size();
    follower_.setPlan(path);
  }

  PluginNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<FrameOnlyCostmap> costmap_;
  TestFollower follower_;
  std::size_t plan_size_ = 0;
  bool up_ = false;
};

}  // namespace

// The entry points the controller_server calls, through nav2_core::Controller
// on the distribution's interface. After Jazzy that is newPathReceived and the
// five-argument computeVelocityCommands, whose transformed plan and goal the
// follower ignores (it steers by its own cursor on the raw plan): the command
// is the one the direct calls give in the lead-in test below.
TEST_F(PastEndFollowerTest, ServerInterfaceRunsTheSameControlLaw)
{
  bringUp(demoProfile());
  const auto path = line({{0.0, 0.0}, {0.0, 60.0}});
  plan_size_ = path.poses.size();
  nav2_core::Controller & server_view = follower_;
  Boat boat;
  boat.x = 25.0;
  boat.y = 61.0;
  boat.yaw = M_PI;
#if MARINE_NAV_NAV2_AFTER_JAZZY
  server_view.newPathReceived(path);
  const auto cmd = server_view.computeVelocityCommands(
    poseOf(boat, 0.0), geometry_msgs::msg::Twist(), nullptr, nav_msgs::msg::Path(),
    geometry_msgs::msg::PoseStamped());
#else
  server_view.setPlan(path);
  const auto cmd = server_view.computeVelocityCommands(
    poseOf(boat, 0.0), geometry_msgs::msg::Twist(), nullptr);
#endif
  EXPECT_EQ(follower_.cursor(), 1);
  const double error = wrap(std::atan2(60.0 - 61.0, 0.0 - 25.0) - boat.yaw);
  EXPECT_NEAR(cmd.twist.angular.z, error, 1e-6);
  EXPECT_NEAR(cmd.twist.linear.x, 10.0 * 0.5 * std::cos(error), 1e-6);
}

// Today's lead-in geometry: a 2-pose transit north from the end of one survey
// line to the start of the next, 60 m over; the boat came out of the U-turn
// past the transit's end and 25 m short of the line start along the new line
// (cross-track 0 on it), heading west down the new line. The goal (10 m) is
// not reached. The command is not zero, it points at the transit's end, and
// it runs at the reduced past-end speed.
TEST_F(PastEndFollowerTest, LeadInOvershootSteersToTheEndAtTheReducedSpeed)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {0.0, 60.0}}));
  Boat boat;
  boat.x = 25.0;
  boat.y = 61.0;
  boat.yaw = M_PI;  // west, down the next line
  const auto cmd = command(boat);
  EXPECT_EQ(follower_.cursor(), 1);  // the done sentinel: past the end
  const double bearing = std::atan2(60.0 - 61.0, 0.0 - 25.0);
  const double error = wrap(bearing - boat.yaw);
  ASSERT_LT(std::abs(error), 5.0 * kDeg);
  // The heading loop on the bearing (gain 1, inside the 0.52 rad/s clamp).
  EXPECT_NEAR(cmd.twist.angular.z, error, 1e-6);
  // 0.5 of 10 m/s, times cos(error) (pointing at it).
  EXPECT_NEAR(cmd.twist.linear.x, 10.0 * 0.5 * std::cos(error), 1e-6);
  EXPECT_LT(cmd.twist.linear.x, 10.0);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
  EXPECT_NEAR(follower_.distanceToGoThisCycle(), std::hypot(25.0, 1.0), 1e-9);

  // Same place, heading north out of the turn: the end is abeam to port, so
  // the boat turns left (positive yaw rate, clamped) at the floor speed.
  boat.yaw = M_PI / 2.0;
  const auto turning = command(boat);
  EXPECT_NEAR(turning.twist.angular.z, 0.52, 1e-9);
  EXPECT_NEAR(turning.twist.linear.x, 10.0 * 0.25, 1e-6);

  // And heading away from it (north-east): still the floor, turning to port.
  boat.yaw = 30.0 * kDeg;
  const auto away = command(boat);
  EXPECT_GT(away.twist.angular.z, 0.0);
  EXPECT_NEAR(away.twist.linear.x, 10.0 * 0.25, 1e-6);
}

// A speed limit from the controller_server (or the avoidance decorator's
// avoid_speed) scales the past-end speed too.
TEST_F(PastEndFollowerTest, TheSpeedLimitAppliesPastTheEnd)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  follower_.setSpeedLimit(4.0, false);
  Boat boat;
  boat.x = 130.0;
  boat.yaw = M_PI;  // pointing straight back at the end
  EXPECT_NEAR(command(boat).twist.linear.x, 4.0 * 0.5, 1e-6);
  follower_.setSpeedLimit(50.0, true);
  EXPECT_NEAR(command(boat).twist.linear.x, 5.0 * 0.5, 1e-6);
}

// Stamped poses give the trajectory speed; past the end the last segment's
// trajectory speed is the path speed, as it is on the segment.
TEST_F(PastEndFollowerTest, TheLastSegmentsTrajectorySpeedIsThePathSpeed)
{
  bringUp(demoProfile());
  auto path = line({{0.0, 0.0}, {100.0, 0.0}});
  path.poses[0].header.stamp = rclcpp::Time(static_cast<int64_t>(100e9));
  path.poses[1].header.stamp = rclcpp::Time(static_cast<int64_t>(150e9));  // 2 m/s
  setPlan(path);
  Boat boat;
  boat.x = 130.0;
  boat.yaw = M_PI;
  EXPECT_NEAR(command(boat).twist.linear.x, 2.0 * 0.5, 1e-6);
}

TEST_F(PastEndFollowerTest, ZeroSpeedFactorRestoresTheZeroCommand)
{
  bringUp(demoProfile());
  ASSERT_TRUE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.0)).successful);
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 130.0;
  boat.y = 20.0;
  const auto cmd = command(boat);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
}

// At the default factor (0, steering off) the last segment's stamps are never
// read: a plan with negative stamps, which rclcpp::Time refuses, gives the
// zero command past the end and does not throw, as on jazzy before past-end
// steering.
TEST_F(PastEndFollowerTest, NegativeStampsAtTheDefaultFactorGiveTheZeroCommand)
{
  bringUp({});
  ASSERT_DOUBLE_EQ(node_->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.0);
  auto path = line({{0.0, 0.0}, {100.0, 0.0}});
  path.poses[0].header.stamp.sec = -20;
  path.poses[1].header.stamp.sec = -10;
  setPlan(path);
  Boat boat;
  boat.x = 130.0;
  boat.y = 20.0;
  geometry_msgs::msg::TwistStamped cmd;
  ASSERT_NO_THROW(cmd = command(boat));
  EXPECT_EQ(follower_.cursor(), 1);  // past the end
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
}

TEST_F(PastEndFollowerTest, ParamsAreDeclaredLiveAndValidated)
{
  bringUp(
    {rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.6),
      rclcpp::Parameter("FollowPath.stall.enabled", false)});
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.6);
  EXPECT_DOUBLE_EQ(
    node_->get_parameter("FollowPath.past_end_min_speed_factor").as_double(), 0.25);
  const auto desc = node_->describe_parameter("FollowPath.past_end_min_speed_factor");
  ASSERT_EQ(desc.floating_point_range.size(), 1u);
  EXPECT_DOUBLE_EQ(desc.floating_point_range[0].from_value, 0.0);
  EXPECT_DOUBLE_EQ(desc.floating_point_range[0].to_value, 1.0);

  auto set = [&](const char * n, const rclcpp::ParameterValue & v) {
      return node_->set_parameter(rclcpp::Parameter(std::string("FollowPath.") + n, v))
             .successful;
    };
  EXPECT_TRUE(set("past_end_speed_factor", rclcpp::ParameterValue(0.0)));
  EXPECT_TRUE(set("past_end_speed_factor", rclcpp::ParameterValue(1.0)));
  EXPECT_FALSE(set("past_end_speed_factor", rclcpp::ParameterValue(1.5)));
  EXPECT_FALSE(set("past_end_speed_factor", rclcpp::ParameterValue(-0.1)));
  EXPECT_FALSE(set("past_end_speed_factor", rclcpp::ParameterValue(std::string("x"))));
  EXPECT_FALSE(set("past_end_min_speed_factor", rclcpp::ParameterValue(0.0)));
  EXPECT_FALSE(set("past_end_min_speed_factor", rclcpp::ParameterValue(1.2)));
  EXPECT_TRUE(set("past_end_min_speed_factor", rclcpp::ParameterValue(0.1)));
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowPath.past_end_speed_factor").as_double(), 1.0);
  EXPECT_DOUBLE_EQ(
    node_->get_parameter("FollowPath.past_end_min_speed_factor").as_double(), 0.1);

  // Live: the accepted values are what the next cycle commands.
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 130.0;
  boat.yaw = 0.0;  // the end straight behind: the floor, 0.1 of the default 1 m/s
  EXPECT_NEAR(command(boat).twist.linear.x, 1.0 * 0.1, 1e-6);
  boat.yaw = M_PI;  // pointing at it: the factor, 1.0
  EXPECT_NEAR(command(boat).twist.linear.x, 1.0 * 1.0, 1e-6);
}

// A YAML value above 1 is out of the descriptor's range: bring-up fails
// loudly, like the follower's other surge fractions.
TEST_F(PastEndFollowerTest, AnOutOfRangeStartupValueFailsLoudly)
{
  EXPECT_ANY_THROW(bringUp({rclcpp::Parameter("FollowPath.past_end_speed_factor", 2.0)}));
}

// Closed loop at the demo's 10 m/s: past the end of a single-segment line,
// 20 m beyond it and 30 m to the side, still heading along the line. The boat
// turns back, reaches the 10 m radius, and is never commanded zero.
TEST_F(PastEndFollowerTest, ClosedLoopAtTenMetresPerSecondConverges)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 120.0;
  boat.y = 30.0;
  boat.yaw = 0.0;
  boat.speed = 10.0;
  const SimResult r = simulate(boat, BoatModel{0.52, 3.0}, at(100.0, 0.0), 10.0, 300.0);
  EXPECT_TRUE(r.reached) << "closest " << r.best_distance << " m, at the end " <<
    r.final_distance << " m";
  EXPECT_LT(r.time_s, 60.0);
  EXPECT_GT(r.past_end_cycles, 0);
  EXPECT_GT(r.min_command_speed, StallConfig().min_command_speed);
  EXPECT_LT(r.verdict_time_s, 0.0) << r.verdict.describe();
}

// The lead-in overshoot itself, closed loop at 10 m/s: out of the U-turn past
// the transit's end, heading north (away from the line start) at full speed.
TEST_F(PastEndFollowerTest, ClosedLoopLeadInOvershootConverges)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {0.0, 60.0}}));
  Boat boat;
  boat.x = 25.0;
  boat.y = 62.0;
  boat.yaw = M_PI / 2.0;
  boat.speed = 10.0;
  const SimResult r = simulate(boat, BoatModel{0.52, 3.0}, at(0.0, 60.0), 10.0, 300.0);
  EXPECT_TRUE(r.reached) << "closest " << r.best_distance << " m";
  EXPECT_LT(r.time_s, 60.0);
  EXPECT_GT(r.min_command_speed, StallConfig().min_command_speed);
  EXPECT_LT(r.verdict_time_s, 0.0) << r.verdict.describe();
}

// The end straight behind the boat (a dead-ahead overshoot): it turns, no
// dithering between the two turn directions, and converges.
TEST_F(PastEndFollowerTest, ClosedLoopEndStraightBehindConverges)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 115.0;
  boat.speed = 10.0;
  const SimResult r = simulate(boat, BoatModel{0.52, 3.0}, at(100.0, 0.0), 10.0, 300.0);
  EXPECT_TRUE(r.reached) << "closest " << r.best_distance << " m";
  EXPECT_LT(r.time_s, 60.0);
  EXPECT_GT(r.min_command_speed, StallConfig().min_command_speed);
  EXPECT_LT(r.verdict_time_s, 0.0) << r.verdict.describe();
}

// Closed loop at an echoboat's 2 m/s, with its gentler turn rate.
TEST_F(PastEndFollowerTest, ClosedLoopAtTwoMetresPerSecondConverges)
{
  bringUp(echoboatProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 110.0;
  boat.y = 15.0;
  boat.yaw = 0.0;
  boat.speed = 2.0;
  const SimResult r = simulate(boat, BoatModel{0.3, 2.0}, at(100.0, 0.0), 10.0, 300.0);
  EXPECT_TRUE(r.reached) << "closest " << r.best_distance << " m";
  EXPECT_LT(r.time_s, 60.0);
  EXPECT_GT(r.min_command_speed, StallConfig().min_command_speed);
  EXPECT_LT(r.verdict_time_s, 0.0) << r.verdict.describe();
}

// An orbit: the boat circles the final pose at 30 m, three times its goal
// tolerance, at 5 m/s (a prescribed track, not closed loop: whatever makes a
// boat circle, the follower must not mistake it for progress). The follower
// keeps commanding a non-zero speed, so stall rule 2 never fires; the distance
// to go does not shrink, so rule 1 ends the goal at the progress window.
TEST_F(PastEndFollowerTest, AnOrbitAroundTheEndTripsStallRule1)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  StallMonitor monitor;
  const StallConfig config;
  const double radius = 30.0;
  const double omega = 5.0 / radius;  // 5 m/s along the circle
  double verdict_time = -1.0;
  StallVerdict verdict;
  double min_command = 1e9;
  int past_end = 0;
  int alongside = 0;
  int nonfinite_distance_cycles = 0;
  for (double t = 0.0; t <= 120.0; t += 0.2) {
    const double a = omega * t;  // counter-clockwise from due east of the end
    Boat boat;
    boat.x = 100.0 + radius * std::cos(a);
    boat.y = radius * std::sin(a);
    boat.yaw = wrap(a + M_PI / 2.0);
    const auto cmd = command(boat, t);
    (follower_.cursor() == 1 ? past_end : alongside)++;
    min_command = std::min(min_command, std::hypot(cmd.twist.linear.x, cmd.twist.linear.y));
    if (!std::isfinite(follower_.distanceToGoThisCycle())) {
      ++nonfinite_distance_cycles;
    }
    // The metric never drops below the orbit's radius.
    EXPECT_GE(follower_.distanceToGoThisCycle(), radius - 1e-6) << "t " << t;
    StallInput in;
    in.now_s = t;
    in.distance_to_go_m = follower_.distanceToGoThisCycle();
    in.command_speed = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);
    const StallVerdict v = monitor.update(in, config);
    if (v.stalled() && verdict_time < 0.0) {
      verdict = v;
      verdict_time = t;
    }
  }
  EXPECT_EQ(nonfinite_distance_cycles, 0) << "distance to go NaN/Inf: is stall.enabled on?";
  // The orbit crosses both the past-end and the alongside half of the plane.
  EXPECT_GT(past_end, 0);
  EXPECT_GT(alongside, 0);
  EXPECT_GT(min_command, config.min_command_speed);
  ASSERT_GE(verdict_time, 0.0) << "no stall verdict in 120 s of orbit";
  EXPECT_EQ(verdict.rule, StallRule::kNoProgress) << verdict.describe();
  EXPECT_NEAR(verdict_time, config.progress_window_s, 1.0) << verdict.describe();
}

// Closed loop, a boat that cannot turn back (a 0.06 rad/s turn-rate limit: a
// 167 m turning circle at 10 m/s, 42 m at the 2.5 m/s floor) wanders off
// instead of converging. Rule 1 ends the goal at the progress window, long
// before the boat happens back past the final pose, and never on a zero
// command.
TEST_F(PastEndFollowerTest, ClosedLoopNotConvergingTripsStallRule1)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 120.0;
  boat.y = 30.0;
  boat.speed = 10.0;
  const SimResult r = simulate(boat, BoatModel{0.06, 3.0}, at(100.0, 0.0), 10.0, 400.0, false);
  ASSERT_GE(r.verdict_time_s, 0.0) << "no stall verdict in 400 s";
  EXPECT_EQ(r.verdict.rule, StallRule::kNoProgress) << r.verdict.describe();
  EXPECT_NEAR(r.verdict_time_s, StallConfig().progress_window_s, 1.0);
  if (r.reached) {
    EXPECT_GT(r.reached_time_s, r.verdict_time_s);
  }
  EXPECT_GT(r.min_command_speed, StallConfig().min_command_speed);
}

// The non-latching behaviour: past the end the follower steers to the end;
// once the boat is back alongside the line it follows the line again.
TEST_F(PastEndFollowerTest, DriftingBackAlongsideFollowsTheLineAgain)
{
  bringUp(demoProfile());
  setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  Boat boat;
  boat.x = 110.0;
  boat.y = 30.0;
  boat.yaw = 0.0;
  const auto past = command(boat, 0.0);
  EXPECT_EQ(follower_.cursor(), 1);
  EXPECT_NEAR(past.twist.linear.x, 10.0 * 0.25, 1e-6);  // the end is behind
  EXPECT_NEAR(follower_.distanceToGoThisCycle(), std::hypot(10.0, 30.0), 1e-9);
  boat.x = 90.0;
  const auto back = command(boat, 0.2);
  EXPECT_EQ(follower_.cursor(), 0);
  // Path following: the arc plus the cross-track, and the full path speed
  // (divided by cos(crab), so at least the 10 m/s before the turn regulators).
  EXPECT_NEAR(follower_.distanceToGoThisCycle(), 10.0 + 30.0, 1e-9);
  EXPECT_GT(back.twist.linear.x, past.twist.linear.x);
}
