#include <marine_nav_behavior_tree/plugins/action/set_task_done.h>
#include <marine_nav_tasks/task.h>
#include "marine_nav_utilities/nav2_compat.hpp"


namespace nav2_compat = marine_nav_utilities::nav2_compat;

namespace marine_nav_behavior_tree
{

using TaskPtr = std::shared_ptr<marine_nav_tasks::Task>;

SetTaskDone::SetTaskDone(const std::string& name, const BT::NodeConfig& config):
  BT::SyncActionNode(name, config)
{

}

BT::PortsList SetTaskDone::providedPorts()
{
  return {
    BT::InputPort<TaskPtr>("task", "{task}", "Task to set as done"),
  };
}

BT::NodeStatus SetTaskDone::tick()
{
  auto task = getInput<TaskPtr>("task");
  if(!task)
  {
    throw BT::RuntimeError("missing required input [task]: ", task.error() );
  }
  if(!task.value())
  {
    // No current task (e.g. mission cleared, or all tasks done and the dispatch
    // catchall ran with a null current_task) — nothing to mark done. Succeed
    // rather than dereferencing a null Task pointer.
    return BT::NodeStatus::SUCCESS;
  }
  task.value()->setDone();
  auto blackboard = config().blackboard;
  auto node = blackboard->get<nav2_compat::BtNode::SharedPtr>("node");
  RCLCPP_DEBUG_STREAM(node->get_logger(), "SetTaskDone  " << task.value()->message().id << " done:" << task.value()->done() << " pointer:" << task.value().get());

  return BT::NodeStatus::SUCCESS;
}

} // namespace marine_nav_behavior_tree

