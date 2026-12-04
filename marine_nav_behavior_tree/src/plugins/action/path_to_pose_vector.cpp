#include "marine_nav_behavior_tree/plugins/action/path_to_pose_vector.h"

#include <utility>
#include <vector>

#include "marine_nav_utilities/nav2_compat.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#if MARINE_NAV_NAV2_AFTER_JAZZY
#include "nav_msgs/msg/goals.hpp"
#endif

// The "poses" output feeds Nav2's RemovePassedGoals and
// ComputePathThroughPoses goals ports: std::vector<PoseStamped> on Jazzy,
// nav_msgs::msg::Goals after Jazzy (BT.CPP rejects the tree when a blackboard
// entry is used with two types).

namespace marine_nav_behavior_tree
{

PathToPoseVector::PathToPoseVector(const std::string& name, const BT::NodeConfig& config):
  BT::SyncActionNode(name, config)
{
}

BT::PortsList PathToPoseVector::providedPorts()
{
  return {
    BT::InputPort<nav_msgs::msg::Path>("path", "{path}", "Path to convert to pose vector"),
#if MARINE_NAV_NAV2_AFTER_JAZZY
    BT::OutputPort<nav_msgs::msg::Goals>("poses", "{poses}", "Goals (the path's poses) to set")
#else
    BT::OutputPort<std::vector<geometry_msgs::msg::PoseStamped> >("poses", "{poses}", "Vector of poses to set")
#endif
  };
}

BT::NodeStatus PathToPoseVector::tick()
{
  auto path = getInput<nav_msgs::msg::Path>("path");
  if(!path)
  {
    throw BT::RuntimeError(name(), " missing required input [path]: ", path.error() );
  }

  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for(const auto& pose: path.value().poses)
  {
    auto p = pose;
    p.header.stamp = builtin_interfaces::msg::Time();   // NEW: zero stamp = "latest" in TF lookups
    poses.push_back(p);
  }

#if MARINE_NAV_NAV2_AFTER_JAZZY
  nav_msgs::msg::Goals goals;
  goals.header.frame_id = path.value().header.frame_id;  // stamp left zero, as the poses'
  goals.goals = std::move(poses);
  setOutput("poses", goals);
#else
  setOutput("poses", poses);
#endif

  return BT::NodeStatus::SUCCESS;
}

} // namespace marine_nav_behavior_tree
