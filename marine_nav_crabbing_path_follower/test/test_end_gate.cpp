// Tests for the survey-line end gate: the pure geometry (end_gate.hpp) and the
// EndGateGoalChecker plugin's parameters and goal-pose handling, against a
// bare LifecycleNode (no controller_server).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"

#include "marine_nav_crabbing_path_follower/end_gate.hpp"
#include "marine_nav_crabbing_path_follower/end_gate_goal_checker.hpp"

using marine_nav_utilities::nav2_compat::PluginNode;
using marine_nav_crabbing_path_follower::EndGateGoalChecker;
using marine_nav_crabbing_path_follower::EndGateResult;
using marine_nav_crabbing_path_follower::evaluateEndGate;

namespace
{

// A line heading east (+x) ending at (100, 0); corridor 20 m, radius 5 m.
EndGateResult east(double x, double y)
{
  return evaluateEndGate(x, y, 100.0, 0.0, 0.0, true, 20.0, 5.0);
}

geometry_msgs::msg::Pose poseAt(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.z = std::sin(yaw / 2.0);
  p.orientation.w = std::cos(yaw / 2.0);
  return p;
}

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcppEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

}  // namespace

TEST(EndGate, BeforeTheGateIsNotReached)
{
  EXPECT_EQ(east(0.0, 0.0), EndGateResult::kNotReached);
  EXPECT_EQ(east(90.0, 0.0), EndGateResult::kNotReached);
  EXPECT_EQ(east(94.0, 3.0), EndGateResult::kNotReached);   // 6.7 m from the goal
  EXPECT_EQ(east(99.0, 15.0), EndGateResult::kNotReached);  // close, but not across
}

TEST(EndGate, PastTheGateInsideTheCorridorIsReached)
{
  EXPECT_EQ(east(100.0, 0.0), EndGateResult::kWithinTolerance);
  EXPECT_EQ(east(101.0, 19.0), EndGateResult::kPastGate);
  EXPECT_EQ(east(130.0, -15.0), EndGateResult::kPastGate);   // a fast overshoot
  EXPECT_EQ(east(100.0, 20.0), EndGateResult::kPastGate);    // on the gate, at the edge
  EXPECT_EQ(east(500.0, 0.0), EndGateResult::kPastGate);
}

TEST(EndGate, PastTheGateOutsideTheCorridorIsNotReached)
{
  // The 2026-10-22 demo case: past the end, 100 m to the side.
  EXPECT_EQ(east(110.0, 100.0), EndGateResult::kNotReached);
  EXPECT_EQ(east(101.0, -20.5), EndGateResult::kNotReached);
}

TEST(EndGate, NearTheGoalIsReachedFromAnySide)
{
  EXPECT_EQ(east(96.0, 0.0), EndGateResult::kWithinTolerance);
  EXPECT_EQ(east(97.0, 3.9), EndGateResult::kWithinTolerance);
  EXPECT_EQ(east(100.0, -4.9), EndGateResult::kWithinTolerance);
}

TEST(EndGate, GateFollowsTheLineDirection)
{
  // A line heading north (+y) to (0, 100): the gate is the line y = 100.
  const double north = M_PI / 2.0;
  EXPECT_EQ(
    evaluateEndGate(10.0, 101.0, 0.0, 100.0, north, true, 20.0, 5.0), EndGateResult::kPastGate);
  EXPECT_EQ(
    evaluateEndGate(10.0, 99.0, 0.0, 100.0, north, true, 20.0, 5.0), EndGateResult::kNotReached);
  // Heading south-west to (0, 0): past the gate means further south-west.
  const double sw = -3.0 * M_PI / 4.0;
  EXPECT_EQ(
    evaluateEndGate(-10.0, -10.0, 0.0, 0.0, sw, true, 20.0, 5.0), EndGateResult::kPastGate);
  EXPECT_EQ(
    evaluateEndGate(10.0, 10.0, 0.0, 0.0, sw, true, 20.0, 5.0), EndGateResult::kNotReached);
}

TEST(EndGate, DisabledPartsAndBadInput)
{
  // No direction: the radius only.
  EXPECT_EQ(
    evaluateEndGate(130.0, 0.0, 100.0, 0.0, 0.0, false, 20.0, 5.0), EndGateResult::kNotReached);
  EXPECT_EQ(
    evaluateEndGate(102.0, 0.0, 100.0, 0.0, 0.0, false, 20.0, 5.0),
    EndGateResult::kWithinTolerance);
  // Corridor 0: the gate is off.
  EXPECT_EQ(
    evaluateEndGate(130.0, 0.0, 100.0, 0.0, 0.0, true, 0.0, 5.0), EndGateResult::kNotReached);
  // Radius 0: only the gate.
  EXPECT_EQ(
    evaluateEndGate(99.0, 0.0, 100.0, 0.0, 0.0, true, 20.0, 0.0), EndGateResult::kNotReached);
  EXPECT_EQ(
    evaluateEndGate(100.5, 0.0, 100.0, 0.0, 0.0, true, 20.0, 0.0), EndGateResult::kPastGate);
  // Non-finite input never counts.
  EXPECT_EQ(
    evaluateEndGate(std::nan(""), 0.0, 100.0, 0.0, 0.0, true, 20.0, 5.0),
    EndGateResult::kNotReached);
  EXPECT_EQ(
    evaluateEndGate(130.0, 0.0, 100.0, 0.0, std::nan(""), true, 20.0, 5.0),
    EndGateResult::kNotReached);
}

class EndGateCheckerTest : public ::testing::Test
{
protected:
  std::shared_ptr<EndGateGoalChecker> make(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    node_ = std::make_shared<PluginNode>("end_gate_test", options);
    auto checker = std::make_shared<EndGateGoalChecker>();
    checker->initialize(node_, "end_gate_goal_checker", nullptr);
    return checker;
  }

  PluginNode::SharedPtr node_;
  geometry_msgs::msg::Twist still_;
};

TEST_F(EndGateCheckerTest, DefaultsAndGoalYawGiveTheGate)
{
  auto checker = make();
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 20.0);
  EXPECT_DOUBLE_EQ(checker->xyGoalTolerance(), 5.0);
  const auto goal = poseAt(100.0, 0.0, 0.0);
  EXPECT_FALSE(checker->isGoalReached(poseAt(90.0, 0.0, 0.0), goal, still_));
  EXPECT_TRUE(checker->isGoalReached(poseAt(120.0, 10.0, 0.0), goal, still_));
  EXPECT_FALSE(checker->isGoalReached(poseAt(120.0, 100.0, 0.0), goal, still_));
  EXPECT_TRUE(checker->isGoalReached(poseAt(97.0, 0.0, 0.0), goal, still_));
  // Stateless: asking again gives the same answers.
  EXPECT_FALSE(checker->isGoalReached(poseAt(90.0, 0.0, 0.0), goal, still_));
  EXPECT_TRUE(checker->isGoalReached(poseAt(120.0, 10.0, 0.0), goal, still_));
}

TEST_F(EndGateCheckerTest, DegenerateGoalOrientationLeavesOnlyTheRadius)
{
  auto checker = make();
  auto goal = poseAt(100.0, 0.0, 0.0);
  goal.orientation.w = 0.0;  // an all-zero quaternion
  EXPECT_FALSE(checker->isGoalReached(poseAt(120.0, 0.0, 0.0), goal, still_));
  EXPECT_TRUE(checker->isGoalReached(poseAt(103.0, 0.0, 0.0), goal, still_));
}

TEST_F(EndGateCheckerTest, IntegerYamlValuesAreAccepted)
{
  auto checker = make(
    {rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", int64_t{40}),
      rclcpp::Parameter("end_gate_goal_checker.xy_goal_tolerance", int64_t{10})});
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 40.0);
  EXPECT_DOUBLE_EQ(checker->xyGoalTolerance(), 10.0);
  geometry_msgs::msg::Pose tolerance;
  geometry_msgs::msg::Twist velocity_tolerance;
  ASSERT_TRUE(checker->getTolerances(tolerance, velocity_tolerance));
  EXPECT_DOUBLE_EQ(tolerance.position.x, 10.0);
}

// The entry points the controller_server calls, through nav2_core::GoalChecker
// on the distribution's interface. After Jazzy they take the path handler's
// transformed plan (unused by the gate), isGoalXYReached is the same test, and
// getTolerances reports the path length tolerance as not measured.
TEST_F(EndGateCheckerTest, ServerInterfaceRunsTheGate)
{
  auto checker = make({rclcpp::Parameter("end_gate_goal_checker.xy_goal_tolerance", 7.0)});
  nav2_core::GoalChecker & server_view = *checker;
  const auto goal = poseAt(100.0, 0.0, 0.0);
  geometry_msgs::msg::Pose tolerance;
  geometry_msgs::msg::Twist velocity_tolerance;
#if MARINE_NAV_NAV2_AFTER_JAZZY
  const nav_msgs::msg::Path plan;
  EXPECT_FALSE(server_view.isGoalReached(poseAt(90.0, 0.0, 0.0), goal, still_, plan));
  EXPECT_TRUE(server_view.isGoalReached(poseAt(120.0, 10.0, 0.0), goal, still_, plan));
  EXPECT_FALSE(server_view.isGoalXYReached(poseAt(90.0, 0.0, 0.0), goal, still_, plan));
  EXPECT_TRUE(server_view.isGoalXYReached(poseAt(120.0, 10.0, 0.0), goal, still_, plan));
  double path_length_tolerance = 0.0;
  ASSERT_TRUE(server_view.getTolerances(tolerance, velocity_tolerance, path_length_tolerance));
  EXPECT_EQ(path_length_tolerance, std::numeric_limits<double>::lowest());
#else
  EXPECT_FALSE(server_view.isGoalReached(poseAt(90.0, 0.0, 0.0), goal, still_));
  EXPECT_TRUE(server_view.isGoalReached(poseAt(120.0, 10.0, 0.0), goal, still_));
  ASSERT_TRUE(server_view.getTolerances(tolerance, velocity_tolerance));
#endif
  EXPECT_DOUBLE_EQ(tolerance.position.x, 7.0);
}

TEST_F(EndGateCheckerTest, InvalidStartupValueFallsBackToTheDefault)
{
  // A non-numeric value is warned and replaced by the default. (A numeric
  // value outside the [0, 1000] descriptor range fails loudly at declare, as
  // the follower's tunables do.)
  auto checker = make(
    {rclcpp::Parameter("end_gate_goal_checker.xy_goal_tolerance", std::string("wide"))});
  EXPECT_DOUBLE_EQ(checker->xyGoalTolerance(), 5.0);
}

TEST_F(EndGateCheckerTest, LiveUpdatesAreValidated)
{
  auto checker = make();
  auto ok = node_->set_parameter(
    rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", 35.0));
  EXPECT_TRUE(ok.successful);
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 35.0);
  auto bad = node_->set_parameter(
    rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", -1.0));
  EXPECT_FALSE(bad.successful);
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 35.0);
  auto wrong_type = node_->set_parameter(
    rclcpp::Parameter("end_gate_goal_checker.xy_goal_tolerance", std::string("far")));
  EXPECT_FALSE(wrong_type.successful);
  EXPECT_DOUBLE_EQ(checker->xyGoalTolerance(), 5.0);
  // Above the [0, 1000] band, as an integer and as a double: refused by the
  // checker's callback (rclcpp checks neither an integer nor, after Jazzy, a
  // double here).
  EXPECT_FALSE(
    node_->set_parameter(
      rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", int64_t{1001})).successful);
  EXPECT_FALSE(
    node_->set_parameter(
      rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", 1000.5)).successful);
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 35.0);
}

TEST_F(EndGateCheckerTest, StartupIntegerAboveTheBandFallsBackToTheDefault)
{
  auto checker = make(
    {rclcpp::Parameter("end_gate_goal_checker.corridor_half_width", int64_t{2000})});
  EXPECT_DOUBLE_EQ(checker->corridorHalfWidth(), 20.0);
}
