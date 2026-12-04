// PathToPoseVector: the path's poses, stamps zeroed, in the type Nav2's
// RemovePassedGoals and ComputePathThroughPoses goals ports take
// (std::vector<PoseStamped> on Jazzy, nav_msgs::msg::Goals after Jazzy).

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "marine_nav_behavior_tree/plugins/action/path_to_pose_vector.h"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "nav_msgs/msg/path.hpp"
#if MARINE_NAV_NAV2_AFTER_JAZZY
#include "nav_msgs/msg/goals.hpp"
#endif

TEST(PathToPoseVector, PosesWithZeroStampsInNav2sGoalsType)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<marine_nav_behavior_tree::PathToPoseVector>("PathToPoseVector");
  auto bb = BT::Blackboard::create();

  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.header.stamp.sec = 7;
  for (int i = 0; i < 3; ++i) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.header.stamp.sec = 1000 + i;
    p.pose.position.x = i;
    path.poses.push_back(p);
  }
  bb->set("path", path);

  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="4"><BehaviorTree ID="T">
         <PathToPoseVector path="{path}" poses="{goals}"/>
       </BehaviorTree></root>)",
    bb);
  ASSERT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);

#if MARINE_NAV_NAV2_AFTER_JAZZY
  const auto goals = bb->get<nav_msgs::msg::Goals>("goals");
  EXPECT_EQ(goals.header.frame_id, "map");
  EXPECT_EQ(goals.header.stamp.sec, 0);
  const std::vector<geometry_msgs::msg::PoseStamped> & poses = goals.goals;
#else
  const auto poses = bb->get<std::vector<geometry_msgs::msg::PoseStamped>>("goals");
#endif
  ASSERT_EQ(poses.size(), 3u);
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(poses[i].pose.position.x, i);
    EXPECT_EQ(poses[i].header.frame_id, "map");
    EXPECT_EQ(poses[i].header.stamp.sec, 0);
    EXPECT_EQ(poses[i].header.stamp.nanosec, 0u);
  }
}
