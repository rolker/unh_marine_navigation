// Regression tests for scanForward, the follower's forward cursor scan
// (path_geometry.hpp). The in-line scan it replaced advanced the cursor onto
// the done sentinel and then read one pose past the end of the plan; the
// garbage PoseStamped it copied threw std::bad_alloc and the controller
// server aborted every survey line a boat overran at speed (demo nav
// rehearsal, 2026-10-21). These tests pin that the scan reports `done` for a
// vehicle past the end of the last segment without reading beyond the final
// pose, and that the look-ahead / curvature regulator sees a straight path
// (no slowdown) past the end.

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "marine_nav_crabbing_path_follower/path_geometry.hpp"

using marine_nav_crabbing_path_follower::circumscribedRadius;
using marine_nav_crabbing_path_follower::CursorScan;
using marine_nav_crabbing_path_follower::curvatureSpeedFactor;
using marine_nav_crabbing_path_follower::distanceToGo;
using marine_nav_crabbing_path_follower::firstNonFinitePosition;
using marine_nav_crabbing_path_follower::isFinitePose;
using marine_nav_crabbing_path_follower::isFiniteTwist;
using marine_nav_crabbing_path_follower::lookaheadPoint;
using marine_nav_crabbing_path_follower::scanForward;

namespace
{

// A straight survey line along +x: poses every `step` metres from 0 to `length`.
std::vector<geometry_msgs::msg::PoseStamped> straightLine(double length, double step)
{
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for (double x = 0.0; x <= length + 1e-9; x += step) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = x;
    poses.push_back(p);
  }
  // The vector holds exactly its poses: a read past poses.back() is past the
  // allocation (what the old scan did), not a spare element.
  poses.shrink_to_fit();
  return poses;
}

geometry_msgs::msg::Point at(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

}  // namespace

TEST(ScanForward, VehicleOnTheLineReportsItsSegmentAndProgress)
{
  const auto poses = straightLine(700.0, 10.0);   // 71 poses, 70 segments
  const CursorScan scan = scanForward(poses, 0, at(345.0, 2.0));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 34);
  EXPECT_NEAR(scan.progress, 5.0, 1e-9);
  EXPECT_NEAR(scan.segment_distance, 10.0, 1e-9);
  EXPECT_NEAR(scan.segment_azimuth, 0.0, 1e-9);
  EXPECT_NEAR(scan.vehicle_distance * scan.sin_error_azimuth, 2.0, 1e-9);   // cross-track
}

TEST(ScanForward, VehicleNearTheEndStaysOnTheLastSegment)
{
  const auto poses = straightLine(700.0, 10.0);
  // 20 m/s with a 2 s look-ahead: the boat is 5 m before the goal.
  const CursorScan scan = scanForward(poses, 68, at(695.0, 0.0));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 69);
  EXPECT_NEAR(scan.progress, 5.0, 1e-9);
}

TEST(ScanForward, VehiclePastTheEndIsDoneAtTheSentinelWithoutReadingBeyondIt)
{
  const auto poses = straightLine(700.0, 10.0);
  const int sentinel = static_cast<int>(poses.size()) - 1;
  // One cycle at 20 m/s past the goal: the overrun that threw std::bad_alloc.
  for (const double x : {700.0, 704.0, 740.0, 1500.0}) {
    const CursorScan scan = scanForward(poses, 69, at(x, 0.0));
    EXPECT_TRUE(scan.done) << "x=" << x;
    EXPECT_EQ(scan.segment, sentinel) << "x=" << x;
  }
  // A start at or beyond the sentinel is clamped to the last traversable
  // segment (the follower returns before scanning when its cursor already
  // holds the sentinel): a vehicle before the end then sits on that segment,
  // a vehicle past it is done, and nothing past the final pose is read.
  const CursorScan before = scanForward(poses, sentinel + 5, at(0.0, 0.0));
  EXPECT_FALSE(before.done);
  EXPECT_EQ(before.segment, sentinel - 1);
  const CursorScan past = scanForward(poses, sentinel + 5, at(900.0, 0.0));
  EXPECT_TRUE(past.done);
  EXPECT_EQ(past.segment, sentinel);
}

TEST(ScanForward, ScanAdvancesAcrossSeveralSegmentsInOneCall)
{
  const auto poses = straightLine(700.0, 10.0);
  // A boat that moved 60 m since the cursor was last advanced.
  const CursorScan scan = scanForward(poses, 10, at(165.0, -1.0));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 16);
  EXPECT_NEAR(scan.progress, 5.0, 1e-9);
}

TEST(ScanForward, VehicleBehindTheSegmentStartKeepsTheSegmentWithNegativeProgress)
{
  const auto poses = straightLine(700.0, 10.0);
  const CursorScan scan = scanForward(poses, 3, at(27.0, 0.0));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 3);
  EXPECT_NEAR(scan.progress, -3.0, 1e-9);
}

TEST(ScanForward, DegeneratePathsAreDone)
{
  std::vector<geometry_msgs::msg::PoseStamped> none;
  EXPECT_TRUE(scanForward(none, 0, at(0.0, 0.0)).done);
  EXPECT_EQ(scanForward(none, 0, at(0.0, 0.0)).segment, 0);
  const auto one = straightLine(0.0, 10.0);
  ASSERT_EQ(one.size(), 1u);
  EXPECT_TRUE(scanForward(one, 0, at(0.0, 0.0)).done);
  EXPECT_EQ(scanForward(one, 0, at(0.0, 0.0)).segment, 0);
}

TEST(ScanForward, NegativeStartSegmentIsClampedToTheFirst)
{
  const auto poses = straightLine(700.0, 10.0);
  const CursorScan scan = scanForward(poses, -4, at(2.0, 0.0));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 0);
  EXPECT_NEAR(scan.progress, 2.0, 1e-9);
}

TEST(ScanForward, LineHeadingNorthWestScansAndEndsLikeAnEastboundOne)
{
  // Same 700 m line, 10 m spacing, rotated to 135 degrees: nothing in the
  // scan may depend on the line heading east.
  const double heading = 3.0 * M_PI / 4.0;
  const double ux = std::cos(heading);
  const double uy = std::sin(heading);
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for (int i = 0; i <= 70; ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = 10.0 * i * ux;
    p.pose.position.y = 10.0 * i * uy;
    poses.push_back(p);
  }
  poses.shrink_to_fit();
  const int sentinel = static_cast<int>(poses.size()) - 1;
  // 345 m along, 2 m to the left (left normal is (-uy, ux)).
  const CursorScan scan =
    scanForward(poses, 10, at(345.0 * ux - 2.0 * uy, 345.0 * uy + 2.0 * ux));
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 34);
  EXPECT_NEAR(scan.progress, 5.0, 1e-9);
  EXPECT_NEAR(scan.segment_distance, 10.0, 1e-9);
  EXPECT_NEAR(scan.segment_azimuth, heading, 1e-9);
  EXPECT_NEAR(scan.vehicle_distance * scan.sin_error_azimuth, 2.0, 1e-9);
  // Overrun past the end of this line is done at the sentinel.
  const CursorScan past = scanForward(poses, 69, at(704.0 * ux, 704.0 * uy));
  EXPECT_TRUE(past.done);
  EXPECT_EQ(past.segment, sentinel);
}

TEST(ScanForward, TwoPosePlanHasOneSegmentThenIsDone)
{
  // A single northbound leg: the smallest traversable plan.
  std::vector<geometry_msgs::msg::PoseStamped> poses(2);
  poses[1].pose.position.y = 100.0;
  poses.shrink_to_fit();
  const CursorScan on = scanForward(poses, 0, at(1.0, 50.0));
  EXPECT_FALSE(on.done);
  EXPECT_EQ(on.segment, 0);
  EXPECT_NEAR(on.progress, 50.0, 1e-9);
  EXPECT_NEAR(on.segment_azimuth, M_PI / 2.0, 1e-9);
  EXPECT_NEAR(on.vehicle_distance * on.sin_error_azimuth, -1.0, 1e-9);   // right of the line
  const CursorScan past = scanForward(poses, 0, at(0.0, 120.0));
  EXPECT_TRUE(past.done);
  EXPECT_EQ(past.segment, 1);
  // A start beyond the only segment is clamped onto it.
  EXPECT_EQ(scanForward(poses, 5, at(0.0, 10.0)).segment, 0);
}

TEST(ScanForward, NonFiniteVehiclePositionIsFlaggedNotDone)
{
  // NaN/Inf makes `progress < segment_distance` false on every segment, which
  // used to read as "past the end": a silent done and zero commands.
  const auto poses = straightLine(700.0, 10.0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & v : {at(nan, 0.0), at(0.0, nan), at(inf, 0.0), at(0.0, -inf)}) {
    const CursorScan scan = scanForward(poses, 12, v);
    EXPECT_TRUE(scan.non_finite_input);
    EXPECT_FALSE(scan.bad_segment);   // the vessel, not the plan
    EXPECT_FALSE(scan.done);
    EXPECT_EQ(scan.segment, 12);   // the cursor does not move
  }
  const CursorScan good = scanForward(poses, 12, at(125.0, 0.0));
  EXPECT_FALSE(good.non_finite_input);
  EXPECT_FALSE(good.bad_segment);
}

TEST(ScanForward, NonFinitePlanPoseIsFlaggedWhereTheScanReachesIt)
{
  auto poses = straightLine(700.0, 10.0);
  poses[20].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  // The scan advances over the good segments and stops at the first one that
  // touches the bad pose (segment 19 ends at pose 20).
  const CursorScan scan = scanForward(poses, 10, at(500.0, 0.0));
  EXPECT_TRUE(scan.non_finite_input);
  EXPECT_TRUE(scan.bad_segment);   // the plan, not the vessel
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 19);
  // A vehicle before the bad pose is unaffected.
  const CursorScan before = scanForward(poses, 10, at(105.0, 0.0));
  EXPECT_FALSE(before.non_finite_input);
  EXPECT_EQ(before.segment, 10);
}

TEST(ScanForward, OverflowingCoordinatesAreFlaggedNotDone)
{
  // Finite but huge coordinates: the differences and distances overflow to
  // Inf, and `progress < segment_distance` would read as past the end (a
  // silent done with a zero command).
  const double huge = 1e308;
  std::vector<geometry_msgs::msg::PoseStamped> poses(3);
  poses[0].pose.position.x = -huge;
  poses[1].pose.position.x = huge;    // segment 0 spans 2e308: Inf length
  poses[2].pose.position.x = huge + 10.0;
  for (const auto & p : poses) {
    ASSERT_TRUE(std::isfinite(p.pose.position.x));
  }
  const CursorScan scan = scanForward(poses, 0, at(0.0, 0.0));
  EXPECT_TRUE(scan.non_finite_input);
  EXPECT_TRUE(scan.bad_segment);   // plan-side overflow: the follower's InvalidPath
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 0);

  // A normal plan with a vehicle far enough ahead that its distance overflows
  // (hypot(1.5e308, 1.5e308) > DBL_MAX): progress is +Inf, which used to
  // advance the scan over every segment and report done.
  const auto line = straightLine(700.0, 10.0);
  const CursorScan far = scanForward(line, 3, at(1.5e308, 1.5e308));
  EXPECT_TRUE(far.non_finite_input);
  // vessel-side overflow (the segment is finite): the follower's NoValidControl
  EXPECT_FALSE(far.bad_segment);
  EXPECT_TRUE(std::isfinite(far.segment_distance));
  EXPECT_FALSE(far.done);
  EXPECT_EQ(far.segment, 3);
}

TEST(ScanForward, OverflowFromAFarPlanIsBlamedOnThePlan)
{
  // A finite segment (length 1e307) at huge finite coordinates and a sane
  // vessel at the origin: the segment length is finite but the vessel's
  // distance to it overflows. That is the plan's fault (the follower's
  // InvalidPath abort), never a vessel fault ridden through under
  // failure_tolerance.
  std::vector<geometry_msgs::msg::PoseStamped> poses(2);
  poses[0].pose.position.x = 1.5e308;
  poses[0].pose.position.y = 1.5e308;
  poses[1].pose.position.x = 1.4e308;
  poses[1].pose.position.y = 1.5e308;
  const CursorScan scan = scanForward(poses, 0, at(0.0, 0.0));
  EXPECT_TRUE(scan.non_finite_input);
  EXPECT_TRUE(std::isfinite(scan.segment_distance));
  EXPECT_TRUE(scan.bad_segment);
  EXPECT_FALSE(scan.done);
  EXPECT_EQ(scan.segment, 0);

  // Both sides huge (a plan beyond the sane limit and a vessel beyond it the
  // other way): it cannot tell, so it is plan-side, the abort.
  std::vector<geometry_msgs::msg::PoseStamped> both(2);
  both[0].pose.position.x = 1e308;
  both[1].pose.position.x = 1e308;
  both[1].pose.position.y = 10.0;
  const CursorScan unsure = scanForward(both, 0, at(-1e308, 0.0));
  EXPECT_TRUE(unsure.non_finite_input);
  EXPECT_TRUE(unsure.bad_segment);
  EXPECT_FALSE(unsure.done);
}

TEST(PlanValidation, EveryPosePositionIsChecked)
{
  // setPlan rejects the plan on the first non-finite x/y position, wherever
  // it is: the look-ahead reads poses the scan has not reached.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto poses = straightLine(700.0, 10.0);
  EXPECT_EQ(firstNonFinitePosition(poses), -1);
  EXPECT_EQ(firstNonFinitePosition({}), -1);

  auto far_ahead = poses;
  far_ahead[60].pose.position.x = inf;
  EXPECT_EQ(firstNonFinitePosition(far_ahead), 60);

  auto two_bad = poses;
  two_bad[45].pose.position.y = nan;
  two_bad[50].pose.position.x = -inf;
  EXPECT_EQ(firstNonFinitePosition(two_bad), 45);   // the first one

  auto bad_goal = poses;
  bad_goal.back().pose.position.y = nan;
  EXPECT_EQ(firstNonFinitePosition(bad_goal), static_cast<int>(poses.size()) - 1);
}

TEST(PlanValidation, NonFinitePlanOrientationWithFinitePositionIsAccepted)
{
  // The follower never reads a plan pose's orientation (only x/y, the header
  // stamp and the first frame_id), and adjustPathOrientations can put a NaN
  // quaternion on an exactly east or west leg (#119) of a line that steers
  // fine. Rejecting it would abort that line with INVALID_PATH, so it passes.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto poses = straightLine(700.0, 10.0);
  poses[45].pose.orientation.x = nan;
  poses[45].pose.orientation.y = nan;
  poses[45].pose.orientation.z = nan;
  poses.back().pose.orientation.w = nan;
  EXPECT_EQ(firstNonFinitePosition(poses), -1);
  // z is not read either.
  poses[10].pose.position.z = nan;
  EXPECT_EQ(firstNonFinitePosition(poses), -1);
}

TEST(PlanValidation, IsFinitePoseChecksEachComponentButNotZ)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  geometry_msgs::msg::Pose good;
  good.orientation.w = 1.0;
  EXPECT_TRUE(isFinitePose(good));
  for (int i = 0; i < 6; ++i) {
    geometry_msgs::msg::Pose p = good;
    double * fields[] = {&p.position.x, &p.position.y, &p.orientation.x,
      &p.orientation.y, &p.orientation.z, &p.orientation.w};
    *fields[i] = nan;
    EXPECT_FALSE(isFinitePose(p)) << "component " << i;
  }
  geometry_msgs::msg::Pose z = good;
  z.position.z = nan;   // unused by the follower
  EXPECT_TRUE(isFinitePose(z));
}

TEST(PlanValidation, ZeroQuaternionIsFiniteAndAccepted)
{
  // An all-zero quaternion is finite (invalid as a rotation, but not NaN), so
  // the vessel check passes it. The default-constructed ROS 2 quaternion has
  // w = 1, so set all four to zero explicitly.
  geometry_msgs::msg::Pose zero_q;
  zero_q.position.x = 12.0;
  zero_q.position.y = -3.0;
  zero_q.orientation.w = 0.0;
  EXPECT_TRUE(isFinitePose(zero_q));
  // The plan check ignores orientation; a zero quaternion passes it too.
  auto poses = straightLine(100.0, 10.0);
  poses[4].pose.orientation.w = 0.0;
  EXPECT_EQ(firstNonFinitePosition(poses), -1);
}

TEST(CommandValidation, IsFiniteTwistChecksAllSixComponents)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  geometry_msgs::msg::Twist good;
  good.linear.x = 2.0;
  good.angular.z = -0.3;
  EXPECT_TRUE(isFiniteTwist(good));
  for (int i = 0; i < 6; ++i) {
    for (const double bad : {nan, inf, -inf}) {
      geometry_msgs::msg::Twist t = good;
      double * fields[] = {&t.linear.x, &t.linear.y, &t.linear.z,
        &t.angular.x, &t.angular.y, &t.angular.z};
      *fields[i] = bad;
      EXPECT_FALSE(isFiniteTwist(t)) << "component " << i << " = " << bad;
    }
  }
}

TEST(CurvatureRegulatorPastTheEnd, StraightLineNearTheGoalIsNoSlowdown)
{
  // 20 m/s x 2 s = 40 m of look-ahead from 5 m before the goal: every
  // look-ahead point clamps to the goal, the three circumfit points are
  // collinear or coincident, the radius is infinite and the factor 1.0.
  const auto poses = straightLine(700.0, 10.0);
  const CursorScan scan = scanForward(poses, 68, at(695.0, 0.0));
  ASSERT_FALSE(scan.done);
  const double lookahead = 40.0;
  const auto foot = lookaheadPoint(poses, scan.segment, scan.progress, 0.0);
  const auto half = lookaheadPoint(poses, scan.segment, scan.progress, lookahead / 2.0);
  const auto la = lookaheadPoint(poses, scan.segment, scan.progress, lookahead);
  EXPECT_NEAR(la.x, 700.0, 1e-9);        // clamped to the goal
  EXPECT_NEAR(half.x, 700.0, 1e-9);
  const double radius = circumscribedRadius(foot, half, la);
  EXPECT_TRUE(std::isinf(radius));
  EXPECT_DOUBLE_EQ(curvatureSpeedFactor(radius, 60.0, 0.3), 1.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

// distanceToGo feeds the stall monitor: remaining arc length from the foot of
// the vehicle on its segment, plus the vehicle's distance from that foot.
TEST(DistanceToGo, OnTheLineIsTheRemainingArcLength)
{
  const auto poses = straightLine(700.0, 10.0);
  EXPECT_NEAR(distanceToGo(poses, 34, at(345.0, 0.0)), 355.0, 1e-9);
  EXPECT_NEAR(distanceToGo(poses, 69, at(699.0, 0.0)), 1.0, 1e-9);
}

TEST(DistanceToGo, CrossTrackDistanceIsAdded)
{
  const auto poses = straightLine(700.0, 10.0);
  // 20 m off the line abeam x = 345: closing the offset counts as progress,
  // drifting away does not.
  EXPECT_NEAR(distanceToGo(poses, 34, at(345.0, 20.0)), 375.0, 1e-9);
  EXPECT_LT(distanceToGo(poses, 34, at(345.0, 10.0)), distanceToGo(poses, 34, at(345.0, 20.0)));
}

TEST(DistanceToGo, BehindTheSegmentStartMeasuresToThatStart)
{
  const auto poses = straightLine(700.0, 10.0);
  EXPECT_NEAR(distanceToGo(poses, 0, at(-30.0, 40.0)), 50.0 + 700.0, 1e-9);
}

TEST(DistanceToGo, PastTheEndIsTheDistanceToTheFinalPose)
{
  // The 2026-10-22 case: a 2-pose line, past the end and 100 m to the side.
  const auto poses = straightLine(100.0, 100.0);
  ASSERT_EQ(poses.size(), 2u);
  const CursorScan scan = scanForward(poses, 0, at(150.0, 100.0));
  ASSERT_TRUE(scan.done);
  EXPECT_NEAR(distanceToGo(poses, scan.segment, at(150.0, 100.0)), std::hypot(50.0, 100.0), 1e-9);
  // Continuous at the end of the last segment.
  EXPECT_NEAR(distanceToGo(poses, 0, at(100.0, 3.0)), 3.0, 1e-9);
  EXPECT_NEAR(distanceToGo(poses, 1, at(100.0, 3.0)), 3.0, 1e-9);
}

TEST(DistanceToGo, DegeneratePlans)
{
  const std::vector<geometry_msgs::msg::PoseStamped> none;
  EXPECT_DOUBLE_EQ(distanceToGo(none, 0, at(1.0, 1.0)), 0.0);
  const auto one = straightLine(0.0, 10.0);
  EXPECT_NEAR(distanceToGo(one, 0, at(3.0, 4.0)), 5.0, 1e-9);
  // A zero-length segment does not divide by zero.
  auto twin = straightLine(0.0, 10.0);
  twin.push_back(twin.back());
  EXPECT_NEAR(distanceToGo(twin, 0, at(3.0, 4.0)), 5.0, 1e-9);
}
