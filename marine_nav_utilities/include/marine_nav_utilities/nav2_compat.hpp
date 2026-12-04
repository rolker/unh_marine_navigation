#ifndef MARINE_NAV_UTILITIES__NAV2_COMPAT_HPP_
#define MARINE_NAV_UTILITIES__NAV2_COMPAT_HPP_

// Nav2 Jazzy / Rolling compatibility aliases, in one place.
//
// FOR NAV2-USING PACKAGES ONLY. marine_nav_utilities itself does not depend on
// Nav2 and nothing inside marine_nav_utilities includes this header; it is
// installed here so the Nav2-using packages of this repository share one
// switch. A package that includes it declares the Nav2 packages it needs:
//   - Rolling: nav2_ros_common (it also comes through nav2_util, nav2_core and
//     nav2_behavior_tree);
//   - Jazzy: nav2_util and rclcpp_lifecycle (nav2_behavior_tree for BtNode).
//
// Also defines MARINE_NAV_NAV2_AFTER_JAZZY (1 on the Rolling branch, 0 on
// Jazzy) for the API changes that are not a type or a name: the controller
// server's path handler (nav2_core::Controller::newPathReceived and the
// five-argument computeVelocityCommands; GoalChecker methods taking the
// transformed plan), BehaviorTreeNavigator::goalCompleted's status argument.
// Tested against Jazzy and Rolling (Nav2 9113449e) only; Kilted has
// nav2_ros_common but the Jazzy controller API, so it is not supported.
//
// The branch is chosen by whether nav2_ros_common's headers are on the include
// path (Nav2 after Jazzy moved the lifecycle node and node_utils there). A
// Rolling build that lacks nav2_ros_common on its include path also lacks
// nav2_util/node_utils.hpp (removed on Rolling), so it stops at the #error
// below instead of silently taking the Jazzy branch (for BtNode that would
// compile and then throw when a BT node reads "node" from the blackboard).

#if __has_include("nav2_ros_common/lifecycle_node.hpp")

#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/node_utils.hpp"

#define MARINE_NAV_NAV2_AFTER_JAZZY 1

namespace marine_nav_utilities
{
namespace nav2_compat
{

// The parent node type nav2_core plugins (Controller, GoalChecker,
// NavigatorBase) and nav2_behaviors timed behaviors are configured with.
using PluginNode = nav2::LifecycleNode;

// The type BtActionServer stores in the BT blackboard under "node".
using BtNode = nav2::LifecycleNode;

using nav2::declare_parameter_if_not_declared;

// ament_index_cpp::get_package_share_directory is gone after Jazzy
// (get_package_share_path); nav2's wrapper picks whichever rclcpp has.
using nav2::get_package_share_directory;

}  // namespace nav2_compat
}  // namespace marine_nav_utilities

#elif __has_include("nav2_util/node_utils.hpp")

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#define MARINE_NAV_NAV2_AFTER_JAZZY 0

namespace marine_nav_utilities
{
namespace nav2_compat
{

using PluginNode = rclcpp_lifecycle::LifecycleNode;

using BtNode = rclcpp::Node;

using nav2_util::declare_parameter_if_not_declared;

using ament_index_cpp::get_package_share_directory;

}  // namespace nav2_compat
}  // namespace marine_nav_utilities

#else
// Neither nav2_ros_common (Nav2 after Jazzy) nor nav2_util/node_utils.hpp
// (Nav2 Jazzy) is on the include path: link the including target to
// nav2_ros_common (Rolling) or nav2_util (Jazzy).
#error "nav2_compat.hpp: no Nav2 node_utils header found (see the comment above)"
#endif

#endif  // MARINE_NAV_UTILITIES__NAV2_COMPAT_HPP_
