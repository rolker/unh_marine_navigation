#ifndef NAV2_BT_NODE_HPP_
#define NAV2_BT_NODE_HPP_

// The type Nav2's BtActionServer stores in the BT blackboard under "node",
// for tests that put a node there: nav2::LifecycleNode after Jazzy
// (nav2_behavior_tree/bt_action_server_impl.hpp sets
// nav2::LifecycleNode::SharedPtr), rclcpp::Node on Jazzy.
//
// Spelled out here rather than taken from nav2_compat::BtNode, so a wrong
// alias in the shim fails these tests (at the static_assert below, and at
// tick, where BT.CPP's blackboard any-cast throws on a type mismatch).
//
// The end-to-end check is in marine_nav_bt_task_navigator:
// test_task_navigator_params (and test_task_navigator_preempt) run a real
// BtActionServer, which sets "node" itself, and TaskNavigator::configure
// reads it back as the shim's BtNode.

#include <type_traits>

#include "marine_nav_utilities/nav2_compat.hpp"

#if __has_include("nav2_ros_common/lifecycle_node.hpp")
#include "nav2_ros_common/lifecycle_node.hpp"
using Nav2BtNode = nav2::LifecycleNode;
#else
#include "rclcpp/rclcpp.hpp"
using Nav2BtNode = rclcpp::Node;
#endif

static_assert(
  std::is_same_v<Nav2BtNode, marine_nav_utilities::nav2_compat::BtNode>,
  "nav2_compat::BtNode is not the type Nav2's BtActionServer stores under \"node\"");

#endif  // NAV2_BT_NODE_HPP_
