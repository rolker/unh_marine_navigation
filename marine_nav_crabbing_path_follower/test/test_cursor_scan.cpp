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
#include <vector>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "marine_nav_crabbing_path_follower/path_geometry.hpp"

using marine_nav_crabbing_path_follower::circumscribedRadius;
using marine_nav_crabbing_path_follower::CursorScan;
using marine_nav_crabbing_path_follower::curvatureSpeedFactor;
using marine_nav_crabbing_path_follower::distanceToGo;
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
