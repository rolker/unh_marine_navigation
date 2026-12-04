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
// The branch is chosen by whether nav2_ros_common's headers are on the include
// path (Nav2 after Jazzy moved the lifecycle node and node_utils there). A
// Rolling build that lacks nav2_ros_common on its include path also lacks
// nav2_util/node_utils.hpp (removed on Rolling), so it stops at the #error
// below instead of silently taking the Jazzy branch (for BtNode that would
// compile and then throw when a BT node reads "node" from the blackboard).

#if __has_include("nav2_ros_common/lifecycle_node.hpp")

#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/node_utils.hpp"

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

}  // namespace nav2_compat
}  // namespace marine_nav_utilities

#elif __has_include("nav2_util/node_utils.hpp")

#include "nav2_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace marine_nav_utilities
{
namespace nav2_compat
{

using PluginNode = rclcpp_lifecycle::LifecycleNode;

using BtNode = rclcpp::Node;

using nav2_util::declare_parameter_if_not_declared;

}  // namespace nav2_compat
}  // namespace marine_nav_utilities

#else
// Neither nav2_ros_common (Nav2 after Jazzy) nor nav2_util/node_utils.hpp
// (Nav2 Jazzy) is on the include path: link the including target to
// nav2_ros_common (Rolling) or nav2_util (Jazzy).
#error "nav2_compat.hpp: no Nav2 node_utils header found (see the comment above)"
#endif

#endif  // MARINE_NAV_UTILITIES__NAV2_COMPAT_HPP_
