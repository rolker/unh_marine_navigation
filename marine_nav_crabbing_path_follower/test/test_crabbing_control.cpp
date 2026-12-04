// Unit test for the marine_control device-control wiring of CrabbingPathFollower
// (unh_marine_autonomy#140 / ADR-0003 — the external marine_control device-control
// ADR, not this workspace's ADR-0003).
//
// CrabbingPathFollower is a Nav2 controller plugin, so its full configure() needs
// a controller_server + costmap. This test instead exercises the extracted
// declareCrabbingDefaultSpeed / declareCrabbingControlParams / bindCrabbingControls
// helpers — the actual code the plugin runs — against a bare LifecycleNode and a
// real ControlServer, with no nav2 bring-up. It checks that:
//   - all fifteen controls (default_speed + fourteen tunables) are advertised with
//     their default FloatingPointRange, UI group, and units;
//   - a platform `<name>.<t>_range` startup override is honoured (and integer
//     bounds are coerced; a malformed range falls back to the default);
//   - an in-range change over the marine_control channel is applied; and
//   - an out-of-range change is rejected by the range, with the value held
//     (a sentinel sent after it confirms the bad change was delivered, not
//     dropped).

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "rcl/time.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"

#include "marine_control/control_server.hpp"
#include "marine_control_interfaces/msg/control_item.hpp"
#include "marine_control_interfaces/msg/control_set.hpp"
#include "marine_control_interfaces/msg/control_value.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/buffer.h"

#include "marine_nav_crabbing_path_follower/crabbing_path_follower.h"

using marine_nav_utilities::nav2_compat::PluginNode;
using marine_control_interfaces::msg::ControlItem;
using marine_control_interfaces::msg::ControlSet;
using marine_control_interfaces::msg::ControlValue;
using std::chrono::milliseconds;

namespace
{
constexpr char kName[] = "FollowPath";
constexpr char kStateTopic[] = "~/control/FollowPath/state";
constexpr char kChangeTopic[] = "~/control/FollowPath/change";

// Declare every control the plugin exposes (default_speed + the fourteen tunables),
// matching what configure() does, so the bound ControlSet is complete.
void declareAll(
  const PluginNode::SharedPtr & node, const std::string & name)
{
  marine_nav_crabbing_path_follower::declareCrabbingDefaultSpeed(node, name);
  marine_nav_crabbing_path_follower::declareCrabbingControlParams(node, name);
}

const ControlItem * findItem(const ControlSet & set, const std::string & name)
{
  for (const auto & item : set.items) {
    if (item.name == name) {
      return &item;
    }
  }
  return nullptr;
}

rclcpp::QoS controlQos()
{
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  qos.durability_volatile();
  return qos;
}

// Initialise rclcpp once for the whole program, before any fixture is
// constructed — a fixture member executor would otherwise build its guard
// condition against an invalid context if init ran per-test in SetUp().
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] ::testing::Environment * const kRclcppEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);
}  // namespace

class CrabbingControlTest : public ::testing::Test
{
protected:
  // Make a controller_server stand-in node, optionally with parameter overrides
  // (used to simulate a platform setting a custom <name>.<t>_range at startup).
  PluginNode::SharedPtr makeNode(
    const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    if (!overrides.empty()) {
      options.parameter_overrides(overrides);
    }
    return std::make_shared<PluginNode>("ctrl_srv", options);
  }
};

TEST_F(CrabbingControlTest, AdvertisesAllControlsWithRangesAndGroups)
{
  auto node = makeNode();
  declareAll(node, kName);

  marine_control::ControlServerOptions opts;
  opts.device_name = "Crabbing Path Follower";
  opts.state_topic = kStateTopic;
  opts.change_topic = kChangeTopic;
  marine_control::ControlServer server(node.get(), opts);
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const ControlSet set = server.build_control_set();
  ASSERT_EQ(set.items.size(), 15u);

  // default_speed: handled separately from the generic helper, with its own
  // permissive panel range so the configure-time fallback is preserved.
  const auto * speed = findItem(set, "FollowPath.default_speed");
  ASSERT_NE(speed, nullptr);
  EXPECT_EQ(speed->type, ControlItem::TYPE_FLOAT);
  EXPECT_EQ(speed->group, "speed");
  EXPECT_EQ(speed->units, "m/s");
  EXPECT_DOUBLE_EQ(speed->min_value, 0.0);
  EXPECT_DOUBLE_EQ(speed->max_value, 20.0);

  // Spot-check representative tunables across the remaining groups.
  const auto * gain = findItem(set, "FollowPath.heading_rate_gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_EQ(gain->type, ControlItem::TYPE_FLOAT);
  EXPECT_EQ(gain->group, "heading");
  EXPECT_DOUBLE_EQ(gain->min_value, 0.0);
  EXPECT_DOUBLE_EQ(gain->max_value, 10.0);

  const auto * la = findItem(set, "FollowPath.lookahead_distance");
  ASSERT_NE(la, nullptr);
  EXPECT_EQ(la->group, "lookahead");
  EXPECT_EQ(la->units, "m");

  const auto * vmin = findItem(set, "FollowPath.pid.gain_v_min");
  ASSERT_NE(vmin, nullptr);
  EXPECT_EQ(vmin->group, "pid");
  EXPECT_EQ(vmin->units, "m/s");

  // Turn-speed regulation (#87): two new controls in the "speed" group.
  const auto * max_crab = findItem(set, "FollowPath.turn_speed_max_crab_deg");
  ASSERT_NE(max_crab, nullptr);
  EXPECT_EQ(max_crab->type, ControlItem::TYPE_FLOAT);
  EXPECT_EQ(max_crab->group, "speed");
  EXPECT_EQ(max_crab->units, "deg");
  EXPECT_DOUBLE_EQ(max_crab->min_value, 0.0);
  EXPECT_DOUBLE_EQ(max_crab->max_value, 90.0);

  const auto * min_factor = findItem(set, "FollowPath.turn_speed_min_factor");
  ASSERT_NE(min_factor, nullptr);
  EXPECT_EQ(min_factor->type, ControlItem::TYPE_FLOAT);
  EXPECT_EQ(min_factor->group, "speed");
  EXPECT_EQ(min_factor->units, "");
  EXPECT_DOUBLE_EQ(min_factor->min_value, 0.0);
  EXPECT_DOUBLE_EQ(min_factor->max_value, 1.0);

  // Anticipatory curvature regulation (#89): another "speed" group control,
  // a radius in metres over [0, 200].
  const auto * curvature = findItem(set, "FollowPath.turn_speed_curvature_min_radius");
  ASSERT_NE(curvature, nullptr);
  EXPECT_EQ(curvature->type, ControlItem::TYPE_FLOAT);
  EXPECT_EQ(curvature->group, "speed");
  EXPECT_EQ(curvature->units, "m");
  EXPECT_DOUBLE_EQ(curvature->min_value, 0.0);
  EXPECT_DOUBLE_EQ(curvature->max_value, 200.0);

  // Past the end of the path (2026-10-22): two surge fractions in "speed".
  for (const char * n : {"FollowPath.past_end_speed_factor",
      "FollowPath.past_end_min_speed_factor"})
  {
    const auto * item = findItem(set, n);
    ASSERT_NE(item, nullptr) << n;
    EXPECT_EQ(item->type, ControlItem::TYPE_FLOAT);
    EXPECT_EQ(item->group, "speed");
    EXPECT_EQ(item->units, "");
    EXPECT_DOUBLE_EQ(item->min_value, 0.0);
    EXPECT_DOUBLE_EQ(item->max_value, 1.0);
  }
}

TEST_F(CrabbingControlTest, PastEndFactorRangeCeilingClampedToDefault)
{
  // Like turn_speed_min_factor: the callback rejects v > 1.0, so a ceiling
  // override above 1.0 is malformed and falls back to [0, 1].
  auto node = makeNode(
    {rclcpp::Parameter(
      "FollowPath.past_end_speed_factor_range", std::vector<double>{0.0, 2.0})});
  declareAll(node, kName);
  marine_control::ControlServer server(node.get());
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);
  const ControlSet set = server.build_control_set();  // findItem points into it
  const auto * item = findItem(set, "FollowPath.past_end_speed_factor");
  ASSERT_NE(item, nullptr);
  EXPECT_DOUBLE_EQ(item->max_value, 1.0);
}

TEST_F(CrabbingControlTest, PastEndFactorRangeMayNarrowTheCeilingButNotRaiseTheFloor)
{
  // past_end_speed_factor's default 0 is "steering off". A floor above 0
  // would clamp that default up and make 0 unsettable, so such a range falls
  // back to the default [0, 1] and the factor stays 0; a narrowed ceiling with
  // the floor at 0 is honoured.
  {
    auto node = makeNode(
      {rclcpp::Parameter(
        "FollowPath.past_end_speed_factor_range", std::vector<double>{0.1, 0.8})});
    declareAll(node, kName);
    EXPECT_DOUBLE_EQ(
      node->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.0);
    marine_control::ControlServer server(node.get());
    marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);
    const ControlSet set = server.build_control_set();
    const auto * item = findItem(set, "FollowPath.past_end_speed_factor");
    ASSERT_NE(item, nullptr);
    EXPECT_DOUBLE_EQ(item->min_value, 0.0);
    EXPECT_DOUBLE_EQ(item->max_value, 1.0);
    EXPECT_TRUE(
      node->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.0))
      .successful);
  }
  {
    auto node = makeNode(
      {rclcpp::Parameter(
        "FollowPath.past_end_speed_factor_range", std::vector<double>{0.0, 0.8})});
    declareAll(node, kName);
    EXPECT_DOUBLE_EQ(
      node->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.0);
    marine_control::ControlServer server(node.get());
    marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);
    const ControlSet set = server.build_control_set();
    const auto * item = findItem(set, "FollowPath.past_end_speed_factor");
    ASSERT_NE(item, nullptr);
    EXPECT_DOUBLE_EQ(item->min_value, 0.0);
    EXPECT_DOUBLE_EQ(item->max_value, 0.8);
  }
}

TEST_F(CrabbingControlTest, PlatformRangeOverrideIsHonoured)
{
  // Platform narrows heading_rate_gain's bounds at startup.
  auto node = makeNode(
    {rclcpp::Parameter("FollowPath.heading_rate_gain_range", std::vector<double>{0.5, 5.0})});
  declareAll(node, kName);

  marine_control::ControlServer server(node.get());  // default topics fine here
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const auto * gain = findItem(server.build_control_set(), "FollowPath.heading_rate_gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_DOUBLE_EQ(gain->min_value, 0.5);
  EXPECT_DOUBLE_EQ(gain->max_value, 5.0);
}

TEST_F(CrabbingControlTest, IntegerRangeOverrideIsAcceptedAndCoerced)
{
  // A platform may write the bounds as integers (`[1, 5]`, the natural YAML
  // form). They must be accepted and coerced to doubles, not rejected with a
  // parameter-type-mismatch throw that would fail controller bring-up.
  auto node = makeNode(
    {rclcpp::Parameter("FollowPath.heading_rate_gain_range", std::vector<int64_t>{1, 5})});
  declareAll(node, kName);

  marine_control::ControlServer server(node.get());
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const auto * gain = findItem(server.build_control_set(), "FollowPath.heading_rate_gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_DOUBLE_EQ(gain->min_value, 1.0);
  EXPECT_DOUBLE_EQ(gain->max_value, 5.0);
}

TEST_F(CrabbingControlTest, MalformedRangeFallsBackToDefault)
{
  // min >= max is malformed -> the built-in default range is used.
  auto node = makeNode(
    {rclcpp::Parameter("FollowPath.heading_rate_gain_range", std::vector<double>{5.0, 1.0})});
  declareAll(node, kName);

  marine_control::ControlServer server(node.get());
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const auto * gain = findItem(server.build_control_set(), "FollowPath.heading_rate_gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_DOUBLE_EQ(gain->min_value, 0.0);
  EXPECT_DOUBLE_EQ(gain->max_value, 10.0);
}

TEST_F(CrabbingControlTest, NegativeOrderedRangeFallsBackToDefault)
{
  // A negative-but-ordered range ([-5, -1]) is ordered yet advertises a band
  // the on-set-parameters callback rejects wholesale (heading_rate_gain is an
  // exclusive ">0" gain). The declare-time guard must treat it as malformed —
  // consistently with how the callback treats values — and fall back to the
  // built-in default range rather than advertise an unsettable band.
  auto node = makeNode(
    {rclcpp::Parameter("FollowPath.heading_rate_gain_range", std::vector<double>{-5.0, -1.0})});
  declareAll(node, kName);

  marine_control::ControlServer server(node.get());
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const auto * gain = findItem(server.build_control_set(), "FollowPath.heading_rate_gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_DOUBLE_EQ(gain->min_value, 0.0);
  EXPECT_DOUBLE_EQ(gain->max_value, 10.0);
}

TEST_F(CrabbingControlTest, TurnSpeedMinFactorRangeCeilingClampedToDefault)
{
  // turn_speed_min_factor's on-set callback hard-rejects v > 1.0 (a surge
  // fraction), so a platform override that widens the advertised ceiling above
  // 1.0 would offer the panel a band the callback rejects wholesale. The
  // declare-time guard treats such an override as malformed and falls back to
  // the built-in default range [0, 1], mirroring the floor defense. (Tunables
  // with no callback upper bound may still widen their ceiling — see
  // PlatformRangeOverrideIsHonoured.)
  auto node = makeNode(
    {rclcpp::Parameter(
      "FollowPath.turn_speed_min_factor_range", std::vector<double>{0.0, 5.0})});
  declareAll(node, kName);

  marine_control::ControlServer server(node.get());
  marine_nav_crabbing_path_follower::bindCrabbingControls(server, kName);

  const auto * min_factor =
    findItem(server.build_control_set(), "FollowPath.turn_speed_min_factor");
  ASSERT_NE(min_factor, nullptr);
  EXPECT_DOUBLE_EQ(min_factor->min_value, 0.0);
  EXPECT_DOUBLE_EQ(min_factor->max_value, 1.0);
}

// A distinct marine_control.namespace yields distinct control topics, so a
// wrapped follower and its wrapper don't collide. The bound parameter names are
// unchanged (always <plugin_name_>.*) — only the panel channel is namespaced.
TEST_F(CrabbingControlTest, NamespaceParamDifferentiatesTopicsWhenWrapped)
{
  auto node = makeNode();
  declareAll(node, kName);

  // Standalone default: namespace == plugin name -> historical topic layout.
  marine_control::ControlServerOptions standalone;
  standalone.state_topic = std::string("~/control/") + kName + "/state";
  standalone.change_topic = std::string("~/control/") + kName + "/change";
  // Wrapped: a distinct namespace -> a non-colliding topic.
  marine_control::ControlServerOptions wrapped;
  wrapped.state_topic = "~/control/FollowPath_inner/state";
  wrapped.change_topic = "~/control/FollowPath_inner/change";

  EXPECT_NE(standalone.state_topic, wrapped.state_topic);
  EXPECT_NE(standalone.change_topic, wrapped.change_topic);

  // Both bind the same parameter set; only the channel differs.
  marine_control::ControlServer s1(node.get(), standalone);
  marine_nav_crabbing_path_follower::bindCrabbingControls(s1, kName);
  ASSERT_EQ(s1.build_control_set().items.size(), 15u);
}

class CrabbingControlChannelTest : public CrabbingControlTest
{
protected:
  void buildServerAndClient()
  {
    node_ = makeNode();
    declareAll(node_, kName);
    marine_control::ControlServerOptions opts;
    opts.state_topic = kStateTopic;
    opts.change_topic = kChangeTopic;
    server_ = std::make_unique<marine_control::ControlServer>(node_.get(), opts);
    marine_nav_crabbing_path_follower::bindCrabbingControls(*server_, kName);

    client_ = std::make_shared<rclcpp::Node>("test_client");
    change_pub_ = client_->create_publisher<ControlValue>(
      "/ctrl_srv/control/FollowPath/change", controlQos());

    exec_.add_node(node_->get_node_base_interface());
    exec_.add_node(client_);
  }

  void sendChange(const std::string & name, double value)
  {
    ControlValue msg;
    msg.name = name;
    msg.value = std::to_string(value);
    change_pub_->publish(msg);
  }

  double paramValue(const std::string & suffix)
  {
    return node_->get_parameter(std::string(kName) + "." + suffix).as_double();
  }

  // Spin both nodes until `predicate()` holds or the timeout elapses.
  bool spinUntil(std::function<bool()> predicate, milliseconds timeout = milliseconds(2000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      exec_.spin_some();
      if (predicate()) {
        return true;
      }
      rclcpp::sleep_for(milliseconds(10));
    }
    return predicate();
  }

  PluginNode::SharedPtr node_;
  std::unique_ptr<marine_control::ControlServer> server_;
  rclcpp::Node::SharedPtr client_;
  rclcpp::Publisher<ControlValue>::SharedPtr change_pub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

TEST_F(CrabbingControlChannelTest, InRangeChangeIsApplied)
{
  buildServerAndClient();
  EXPECT_DOUBLE_EQ(paramValue("heading_rate_gain"), 1.0);  // default

  ASSERT_TRUE(
    spinUntil(
      [this] {
        sendChange("FollowPath.heading_rate_gain", 5.0);
        return std::abs(paramValue("heading_rate_gain") - 5.0) < 1e-9;
      }))
    << "in-range change to heading_rate_gain was not applied over the channel";
}

TEST_F(CrabbingControlChannelTest, OutOfRangeChangeIsRejected)
{
  buildServerAndClient();

  // Drive to a known in-range baseline first.
  ASSERT_TRUE(
    spinUntil(
      [this] {
        sendChange("FollowPath.heading_rate_gain", 5.0);
        return std::abs(paramValue("heading_rate_gain") - 5.0) < 1e-9;
      }));

  // Request an out-of-range value (default max is 10), then an in-range
  // sentinel. RELIABLE ordered delivery means a landed sentinel proves the bad
  // change was delivered and rejected, not dropped.
  sendChange("FollowPath.heading_rate_gain", 999.0);
  ASSERT_TRUE(
    spinUntil(
      [this] {
        sendChange("FollowPath.heading_rate_gain", 8.0);
        return std::abs(paramValue("heading_rate_gain") - 8.0) < 1e-9;
      }))
    << "sentinel after the out-of-range change never landed";

  // The out-of-range value must never have taken effect (cap held at 10).
  EXPECT_LE(paramValue("heading_rate_gain"), 10.0);
  EXPECT_DOUBLE_EQ(paramValue("heading_rate_gain"), 8.0);
}

TEST_F(CrabbingControlChannelTest, TurnSpeedMinFactorAboveOneIsRejected)
{
  buildServerAndClient();
  EXPECT_DOUBLE_EQ(paramValue("turn_speed_min_factor"), 0.3);  // default

  // Drive to a known in-range baseline first.
  ASSERT_TRUE(
    spinUntil(
      [this] {
        sendChange("FollowPath.turn_speed_min_factor", 0.5);
        return std::abs(paramValue("turn_speed_min_factor") - 0.5) < 1e-9;
      }));

  // turn_speed_min_factor is a surge fraction: values > 1.0 are rejected — by
  // the [0,1] FloatingPointRange descriptor and, redundantly, by the on-set
  // callback's explicit `v > 1.0` branch (the one callback branch with an
  // upper-bound check). Send an out-of-range value then an in-range sentinel;
  // RELIABLE ordered delivery means a landed sentinel proves the bad change was
  // delivered and rejected, not merely dropped.
  sendChange("FollowPath.turn_speed_min_factor", 2.0);
  ASSERT_TRUE(
    spinUntil(
      [this] {
        sendChange("FollowPath.turn_speed_min_factor", 0.7);
        return std::abs(paramValue("turn_speed_min_factor") - 0.7) < 1e-9;
      }))
    << "sentinel after the out-of-range change never landed";

  // The out-of-range value must never have taken effect (cap held at 1.0).
  EXPECT_LE(paramValue("turn_speed_min_factor"), 1.0);
  EXPECT_DOUBLE_EQ(paramValue("turn_speed_min_factor"), 0.7);
}

// ---------------------------------------------------------------------------
// Stall detection and the done latch, through the real CrabbingPathFollower
// (configure + activate + setPlan + computeVelocityCommands) on a bare
// LifecycleNode. The costmap stand-in only supplies the global frame id; the
// tf buffer holds one static transform so the "map" frame exists. The node's
// clock is wall time, so the stall timeouts are set short.
// ---------------------------------------------------------------------------

namespace
{

// Costmap2DROS stand-in: the follower only asks it for the global frame.
class FrameOnlyCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  FrameOnlyCostmap()
  : nav2_costmap_2d::Costmap2DROS("stall_test_costmap")
  {
    global_frame_ = "map";
  }
};

// A goal checker that is never satisfied and counts isGoalReached calls (the
// follower must not call it: SimpleGoalChecker is stateful).
class NeverReachedGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const PluginNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
#if MARINE_NAV_NAV2_AFTER_JAZZY
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &, const nav_msgs::msg::Path &) override
  {
    ++reached_calls;
    return false;
  }
  bool isGoalXYReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &, const nav_msgs::msg::Path &) override
  {
    ++reached_calls;
    return false;
  }
  bool getTolerances(
    geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist &,
    double & path_length_tolerance) override
  {
    path_length_tolerance = std::numeric_limits<double>::lowest();
#else
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override
  {
    ++reached_calls;
    return false;
  }
  bool getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist &) override
  {
#endif
    ++tolerance_calls;
    pose.position.x = 10.0;
    pose.position.y = 10.0;
    return true;
  }
  int reached_calls = 0;
  int tolerance_calls = 0;
};

// A tf buffer that counts the lookups the follower's pose transform makes
// (nav2_util::transformPoseInTargetFrame -> BufferInterface::transform calls
// this overload once per transform).
class CountingBuffer : public tf2_ros::Buffer
{
public:
  using tf2_ros::Buffer::Buffer;
  using tf2_ros::Buffer::lookupTransform;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target_frame, const std::string & source_frame,
    const tf2::TimePoint & time, const tf2::Duration timeout) const override
  {
    ++lookups;
    return tf2_ros::Buffer::lookupTransform(target_frame, source_frame, time, timeout);
  }
  mutable int lookups = 0;
};

// The follower with its protected cursor visible to the tests.
class TestFollower : public marine_nav_crabbing_path_follower::CrabbingPathFollower
{
public:
  int cursor() const {return current_segment_;}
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

}  // namespace

// The follower with stall detection off (the declared default: stall.enabled
// is not set) and the stall timeouts set short (the node's clock is wall
// time), so a test here shows within seconds that the short timeouts have no
// effect while stall detection is off.
class FollowerDoneTest : public CrabbingControlTest
{
protected:
  // The parameter overrides the follower is configured with.
  virtual std::vector<rclcpp::Parameter> parameters() const
  {
    return {
      rclcpp::Parameter("FollowPath.stall.zero_command_timeout_s", 0.5),
      rclcpp::Parameter("FollowPath.stall.progress_window_s", 1.0),
      rclcpp::Parameter("FollowPath.stall.restart_gap_s", 0.5),
    };
  }

  void SetUp() override
  {
    node_ = makeNode(parameters());
    tf_ = std::make_shared<CountingBuffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped anchor;
    anchor.header.frame_id = "map";
    anchor.child_frame_id = "anchor";
    anchor.transform.rotation.w = 1.0;
    tf_->setTransform(anchor, "test", true);
    costmap_ = std::make_shared<FrameOnlyCostmap>();
    follower_.configure(node_, kName, tf_, costmap_);
    follower_.activate();
  }

  void TearDown() override
  {
    // Every case drives the follower through step() with checker_: the
    // follower must never call isGoalReached (SimpleGoalChecker is stateful).
    EXPECT_EQ(checker_.reached_calls, 0);
    follower_.deactivate();
    follower_.cleanup();
  }

  geometry_msgs::msg::TwistStamped step(double x, double y, const std::string & frame = "map")
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame;
    pose.header.stamp = node_->get_clock()->now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.w = 1.0;
    rclcpp::sleep_for(milliseconds(20));
    return follower_.computeVelocityCommands(pose, geometry_msgs::msg::Twist(), &checker_);
  }

  // Step at (x, y) until FailedToMakeProgress or `seconds` of wall time.
  // Returns the exception text, or "" if none was thrown.
  std::string stepUntilStall(double x, double y, double seconds, double dy_per_step = 0.0)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      try {
        step(x, y);
      } catch (const nav2_core::FailedToMakeProgress & e) {
        return e.what();
      }
      y += dy_per_step;
    }
    return "";
  }

  // No plan yet, then a one-pose plan: a non-finite pose returns the zero
  // command (no throw); with a line to follow the same pose throws.
  void expectNonFinitePoseWithNoLineToFollowReturnsZero()
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    geometry_msgs::msg::TwistStamped cmd;
    // No plan yet.
    ASSERT_NO_THROW(cmd = step(nan, 5.0));
    EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
    // A one-pose plan.
    follower_.setPlan(line({{0.0, 0.0}}));
    ASSERT_NO_THROW(cmd = step(nan, 5.0));
    EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
    // With a line to follow the same pose throws.
    follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
    EXPECT_THROW(step(nan, 5.0), nav2_core::NoValidControl);
  }

  PluginNode::SharedPtr node_;
  std::shared_ptr<CountingBuffer> tf_;
  std::shared_ptr<FrameOnlyCostmap> costmap_;
  NeverReachedGoalChecker checker_;
  TestFollower follower_;
};

// The same, with stall detection turned on (stall.enabled true), as a vessel
// that wants the field behaviour sets it.
class FollowerStallTest : public FollowerDoneTest
{
protected:
  std::vector<rclcpp::Parameter> parameters() const override
  {
    auto params = FollowerDoneTest::parameters();
    params.emplace_back("FollowPath.stall.enabled", true);
    return params;
  }
};

// The 2026-10-22 demo failure: a 2-pose line, the boat past the end and 100 m
// to the side, the goal checker not satisfied. With past-end steering off
// (past_end_speed_factor 0, the behaviour of that day) the follower commands
// zero, and the stall monitor turns that into FailedToMakeProgress after the
// timeout.
TEST_F(FollowerStallTest, PastTheEndWithSteeringOffFailsAfterTheZeroCommandTimeout)
{
  ASSERT_TRUE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.0))
    .successful);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  const auto start = std::chrono::steady_clock::now();
  // Before the timeout: zero commands, no exception.
  for (int i = 0; i < 5; ++i) {
    const auto cmd = step(150.0, 100.0);
    EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
  }
  const std::string what = stepUntilStall(150.0, 100.0, 3.0);
  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - start).count();
  ASSERT_FALSE(what.empty()) << "no FailedToMakeProgress within 3 s";
  EXPECT_GE(elapsed, 0.5);
  EXPECT_NE(what.find("rule 2"), std::string::npos) << what;
  EXPECT_NE(what.find("window 1.0 s"), std::string::npos) << what;
  EXPECT_NE(what.find("best"), std::string::npos) << what;
  EXPECT_NE(what.find("current"), std::string::npos) << what;
  EXPECT_NE(what.find("cursor segment 1 of 1"), std::string::npos) << what;
  EXPECT_NE(what.find("2 plan poses"), std::string::npos) << what;
  // Latched: thrown again on the next cycle. (In Nav2 Jazzy the first
  // FailedToMakeProgress already ends the goal; failure_tolerance applies to
  // NoValidControl only.)
  EXPECT_THROW(step(150.0, 100.0), nav2_core::FailedToMakeProgress);
  // The follower never asked the stateful goal checker.
  EXPECT_EQ(checker_.reached_calls, 0);
}

// The same place with past-end steering on (past_end_speed_factor 0.5, the
// field value): the follower steers to the final pose at a non-zero speed, so
// rule 2 does not fire; a boat that does not close on it (here: does not move
// at all) trips rule 1 instead.
TEST_F(FollowerStallTest, PastTheEndSteersBackAndAStuckBoatTripsRule1)
{
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5))
    .successful);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  const auto cmd = step(150.0, 100.0);
  EXPECT_EQ(follower_.cursor(), 1);
  // Heading east (yaw 0), the end is behind to starboard: the floor speed
  // (0.25 of the default 1 m/s) and a turn to starboard.
  EXPECT_NEAR(cmd.twist.linear.x, 0.25, 1e-9);
  EXPECT_LT(cmd.twist.angular.z, 0.0);
  const std::string what = stepUntilStall(150.0, 100.0, 3.0);
  ASSERT_FALSE(what.empty()) << "no FailedToMakeProgress within 3 s";
  EXPECT_NE(what.find("rule 1"), std::string::npos) << what;
  EXPECT_EQ(checker_.reached_calls, 0);
}

TEST_F(FollowerStallTest, ANewGoalClearsTheVerdictAndASameGoalReissueDoesNot)
{
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  ASSERT_FALSE(stepUntilStall(150.0, 100.0, 3.0).empty());
  // The avoidance decorator's same-goal re-issue keeps the verdict.
  follower_.setPlan(line({{0.0, 0.0}, {50.0, 0.0}, {100.0, 0.0}}));
  EXPECT_THROW(step(150.0, 100.0), nav2_core::FailedToMakeProgress);
  // A genuinely new line starts clean.
  follower_.setPlan(line({{0.0, 200.0}, {100.0, 200.0}}));
  EXPECT_NO_THROW(step(10.0, 200.0));
}

TEST_F(FollowerStallTest, AGapBetweenCyclesRestartsTheMonitor)
{
  // The behavior tree retries the same goal after a 5 s Wait: the gap
  // (restart_gap_s, 0.5 s here) clears the latched verdict.
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  ASSERT_FALSE(stepUntilStall(150.0, 100.0, 3.0).empty());
  rclcpp::sleep_for(milliseconds(700));
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_NO_THROW(step(150.0, 100.0));
}

TEST_F(FollowerStallTest, SidewaysDriftNextToTheLineTripsRule1)
{
  // Commanding speed but drifting away from the line, abeam of its middle: the
  // distance to go grows, so rule 1 fires at the progress window.
  follower_.setPlan(line({{0.0, 0.0}, {200.0, 0.0}}));
  const std::string what = stepUntilStall(100.0, 5.0, 4.0, 0.3);
  ASSERT_FALSE(what.empty());
  EXPECT_NE(what.find("rule 1"), std::string::npos) << what;
}

TEST_F(FollowerStallTest, AvoidingPausesTheRules)
{
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  follower_.setAvoiding(true);
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.5).empty());
  follower_.setAvoiding(false);
  EXPECT_FALSE(stepUntilStall(150.0, 100.0, 3.0).empty());
}

TEST_F(FollowerStallTest, DisabledNeverThrows)
{
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowPath.stall.enabled", false))
    .successful);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.5).empty());
}

// Stall detection and past-end steering are off by default
// (unh_marine_navigation#122): over the 2026-10-22 scenario, with the short
// timeouts set, the follower commands zero and never throws, as before the
// stall wiring. The avoidance decorator's per-cycle setAvoiding signal
// (977d8a1) changes nothing either.
TEST_F(FollowerDoneTest, StallIsOffByDefaultAndNeverThrows)
{
  EXPECT_FALSE(node_->get_parameter("FollowPath.stall.enabled").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.0);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  follower_.setAvoiding(true);
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.0).empty());
  follower_.setAvoiding(false);
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.5).empty());
  const auto cmd = step(150.0, 100.0);
  EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
  // With stall detection off the goal checker is not queried at all.
  EXPECT_EQ(checker_.tolerance_calls, 0);
}

// How a vessel turns it on while running (`ros2 param set ...
// FollowPath.stall.enabled true`): the monitor starts clean and the same
// scenario then ends in FailedToMakeProgress.
TEST_F(FollowerDoneTest, EnablingStallLiveMakesItThrow)
{
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.0).empty());
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowPath.stall.enabled", true))
    .successful);
  EXPECT_FALSE(stepUntilStall(150.0, 100.0, 3.0).empty());
}

// Fix A: the done sentinel is not a latch. With past-end steering on
// (past_end_speed_factor 0.5, the field value) the follower steers to the final
// pose past the end (heading east, the end is behind: the floor speed, 0.25 of
// the default 1 m/s); once the boat drifts back alongside the line it follows
// the line again at the full speed.
TEST_F(FollowerDoneTest, DriftingBackAlongsideTheLineReEngages)
{
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5))
    .successful);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(50.0, 0.0).twist.linear.x, 0.0);
  const auto past = step(110.0, 5.0);
  EXPECT_NEAR(past.twist.linear.x, 0.25, 1e-9);
  EXPECT_EQ(follower_.cursor(), 1);  // the done sentinel
  const auto back = step(90.0, 5.0);
  EXPECT_GE(back.twist.linear.x, 1.0 - 1e-9);
  EXPECT_EQ(follower_.cursor(), 0);
}

// The same at the default past_end_speed_factor 0 (steering off): past the
// end the command is zero, as on jazzy before past-end steering, and the boat
// drifting back alongside the line follows it again at the full speed.
TEST_F(FollowerDoneTest, DriftingBackAlongsideTheLineReEngagesAtTheDefaultFactor)
{
  ASSERT_DOUBLE_EQ(node_->get_parameter("FollowPath.past_end_speed_factor").as_double(), 0.0);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(50.0, 0.0).twist.linear.x, 0.0);
  const auto past = step(110.0, 5.0);
  EXPECT_DOUBLE_EQ(past.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(past.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(past.twist.angular.z, 0.0);
  EXPECT_EQ(follower_.cursor(), 1);  // the done sentinel
  const auto back = step(90.0, 5.0);
  EXPECT_GE(back.twist.linear.x, 1.0 - 1e-9);
  EXPECT_EQ(follower_.cursor(), 0);
}

TEST_F(FollowerDoneTest, DriftingBackOnAMultiSegmentLineReEngagesOnTheLastSegment)
{
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("FollowPath.past_end_speed_factor", 0.5))
    .successful);
  follower_.setPlan(line({{0.0, 0.0}, {50.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(75.0, 0.0).twist.linear.x, 0.0);
  EXPECT_NEAR(step(120.0, 0.0).twist.linear.x, 0.25, 1e-9);  // past the end, end behind
  EXPECT_EQ(follower_.cursor(), 2);
  EXPECT_GT(step(80.0, 2.0).twist.linear.x, 0.0);
  EXPECT_EQ(follower_.cursor(), 1);
}

// The import of a7f3dbd steps the sentinel back in a local (start_segment),
// not in the member, so a cycle that ends in the bad-input NoValidControl
// leaves the cursor where it was (part 1's guarantee). A non-finite vessel
// pose while on the done sentinel throws NoValidControl and the cursor stays
// on the sentinel; the next good pose alongside the line re-engages.
TEST_F(FollowerDoneTest, NonFinitePoseOnTheSentinelLeavesTheCursorThere)
{
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(50.0, 0.0).twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(step(110.0, 5.0).twist.linear.x, 0.0);
  ASSERT_EQ(follower_.cursor(), 1);  // the done sentinel
  EXPECT_THROW(
    step(std::numeric_limits<double>::quiet_NaN(), 5.0), nav2_core::NoValidControl);
  EXPECT_EQ(follower_.cursor(), 1);  // still the sentinel, not stepped back
  EXPECT_GT(step(90.0, 5.0).twist.linear.x, 0.0);
  EXPECT_EQ(follower_.cursor(), 0);
}

// On the early return (no plan, or a one-pose plan) a non-finite pose returns
// the zero command, as before the stall wiring; the NoValidControl throw
// applies only once there is a line to follow. With stall detection off the
// early path does not transform the pose at all; with it on, it does (for the
// stall monitor), and the outcome is the same.
TEST_F(FollowerDoneTest, NonFinitePoseWithNoLineToFollowReturnsZero)
{
  expectNonFinitePoseWithNoLineToFollowReturnsZero();
}

TEST_F(FollowerStallTest, NonFinitePoseWithNoLineToFollowReturnsZero)
{
  expectNonFinitePoseWithNoLineToFollowReturnsZero();
}

// Stall detection on: a non-finite pose on the early path (here a one-pose
// plan) feeds the stall monitor no distance to go. A made-up 0 there would
// seed rule 1's reference with 0, after which no progress can count, so the
// steady run along the same-goal line that follows would trip rule 1 at the
// 1 s window. The node's clock (ROS time, no sim time) is set by hand through
// rcl's ROS-time override, 20 ms per cycle, so machine load cannot stretch the
// run past the restart gap and hide a regression.
TEST_F(FollowerStallTest, ABadPoseOnTheEarlyPathDoesNotSeedRule1)
{
  auto clock = node_->get_clock();
  ASSERT_EQ(clock->get_clock_type(), RCL_ROS_TIME);
  rcl_clock_t * handle = clock->get_clock_handle();
  int64_t t = clock->now().nanoseconds();
  ASSERT_EQ(rcl_set_ros_time_override(handle, t), RCL_RET_OK);
  ASSERT_EQ(rcl_enable_ros_time_override(handle), RCL_RET_OK);
  // Turn the override off on every exit, a failed assertion included.
  struct OverrideOff
  {
    rcl_clock_t * handle;
    ~OverrideOff() {EXPECT_EQ(rcl_disable_ros_time_override(handle), RCL_RET_OK);}
  } override_off{handle};

  follower_.setPlan(line({{100.0, 0.0}}));
  EXPECT_DOUBLE_EQ(
    step(std::numeric_limits<double>::quiet_NaN(), 0.0).twist.linear.x, 0.0);
  // The same goal: setPlan keeps the monitor (a genuinely new line resets it).
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  // 75 cycles of 20 ms clock time (1.5 s, past the 1 s window), 0.5 m each:
  // 25 m/s against the 10 m min_progress_m.
  double x = 0.0;
  for (int i = 0; i < 75; ++i) {
    t += 20'000'000;
    ASSERT_EQ(rcl_set_ros_time_override(handle, t), RCL_RET_OK);
    ASSERT_NO_THROW(step(x, 0.0)) << "at x " << x;
    x += 0.5;
  }
}

// Stall detection off: the early path (no plan, or a one-pose plan) does no TF
// lookup, as before the stall wiring, so it cannot log a TF ERROR or wait for
// transform_tolerance; with a line to follow the pose is transformed once per
// cycle.
TEST_F(FollowerDoneTest, StallOffDoesNoTransformOnTheEarlyPath)
{
  // Poses in "anchor", not the costmap frame, so a Nav2 that short-cuts a
  // same-frame transform still makes the lookup this test counts.
  const int before = tf_->lookups;
  step(5.0, 5.0, "anchor");  // no plan yet
  follower_.setPlan(line({{0.0, 0.0}}));
  step(5.0, 5.0, "anchor");  // a one-pose plan
  EXPECT_EQ(tf_->lookups, before);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(50.0, 0.0, "anchor").twist.linear.x, 0.0);
  EXPECT_EQ(tf_->lookups, before + 1);
}

// Stall detection on: the early path transforms the pose for the stall
// monitor, still once per cycle.
TEST_F(FollowerStallTest, StallOnTransformsOnTheEarlyPathOncePerCycle)
{
  // Poses in "anchor", not the costmap frame, so a Nav2 that short-cuts a
  // same-frame transform still makes the lookup this test counts.
  const int before = tf_->lookups;
  step(5.0, 5.0, "anchor");  // no plan yet
  EXPECT_EQ(tf_->lookups, before + 1);
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_GT(step(50.0, 0.0, "anchor").twist.linear.x, 0.0);
  EXPECT_EQ(tf_->lookups, before + 2);
}

TEST_F(CrabbingControlTest, StallParamsAreDeclaredWithRangesAndAcceptIntegers)
{
  auto node = makeNode({rclcpp::Parameter("FollowPath.stall.progress_window_s", int64_t{45})});
  marine_nav_crabbing_path_follower::declareCrabbingStallParams(node, kName);
  EXPECT_FALSE(node->get_parameter("FollowPath.stall.enabled").as_bool());
  EXPECT_EQ(node->get_parameter("FollowPath.stall.progress_window_s").as_int(), 45);
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.stall.min_progress_m").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(
    node->get_parameter("FollowPath.stall.zero_command_timeout_s").as_double(), 5.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.stall.min_command_speed").as_double(), 0.05);
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.stall.max_avoid_hold_s").as_double(), 120.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.stall.at_goal_timeout_s").as_double(), 30.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.stall.restart_gap_s").as_double(), 2.0);
  const auto desc = node->describe_parameter("FollowPath.stall.max_avoid_hold_s");
#if MARINE_NAV_NAV2_AFTER_JAZZY
  // rclcpp after Jazzy refuses a non-double value of a parameter with a
  // floating-point range, so there is none; the follower checks the band.
  EXPECT_TRUE(desc.floating_point_range.empty());
#else
  ASSERT_EQ(desc.floating_point_range.size(), 1u);
  EXPECT_DOUBLE_EQ(desc.floating_point_range[0].to_value, 3600.0);
#endif
}

TEST_F(FollowerStallTest, StallParamsAreLiveAndValidated)
{
  EXPECT_TRUE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.zero_command_timeout_s", 3))
    .successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.zero_command_timeout_s", 0.0))
    .successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.min_progress_m", std::string("x")))
    .successful);
  EXPECT_TRUE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.min_command_speed", 0.0))
    .successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.enabled", 1)).successful);
  EXPECT_TRUE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.progress_window_s", 10.0))
    .successful);
  // Above the band ([0, 600] s), as an integer and as a double: refused by
  // the follower's callback (rclcpp checks neither an integer nor, after
  // Jazzy, a double here), and the 3 s timeout stays.
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.zero_command_timeout_s", 601))
    .successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("FollowPath.stall.zero_command_timeout_s", 601.0))
    .successful);
  // The 3 s zero-command timeout (and 10 s window) are in force: no verdict
  // within 1.5 s.
  follower_.setPlan(line({{0.0, 0.0}, {100.0, 0.0}}));
  EXPECT_TRUE(stepUntilStall(150.0, 100.0, 1.5).empty());
}
