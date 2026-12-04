#ifndef MARINE_NAV_BT_TASK_NAVIGATOR_TASK_NAVIGATOR_H
#define MARINE_NAV_BT_TASK_NAVIGATOR_TASK_NAVIGATOR_H

#include "nav2_core/behavior_tree_navigator.hpp"
#include "marine_nav_interfaces/action/run_tasks.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include "nav2_behavior_tree/ros_topic_logger.hpp"

namespace marine_nav_bt_task_navigator
{

class TaskNavigator
  : public nav2_core::BehaviorTreeNavigator<
    marine_nav_interfaces::action::RunTasks>
{
public:
  using ActionT = marine_nav_interfaces::action::RunTasks;

  TaskNavigator()
  : BehaviorTreeNavigator()
  {
  }

  bool configure(
    marine_nav_utilities::nav2_compat::PluginNode::WeakPtr parent_node,
    std::shared_ptr<nav2_util::OdomSmoother> odom_smoother) override;

  bool activate() override;

  std::string getDefaultBTFilepath(
    marine_nav_utilities::nav2_compat::PluginNode::WeakPtr node) override;

  std::string getName() override {return std::string("run_tasks");}

protected:
  bool goalReceived(ActionT::Goal::ConstSharedPtr goal) override;

  void onLoop() override;

  void onPreempt(typename ActionT::Goal::ConstSharedPtr goal) override;

#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Nav2 after Jazzy passes the status by non-const reference.
  void goalCompleted(
    typename ActionT::Result::SharedPtr result,
    nav2_behavior_tree::BtStatus & final_bt_status) override;
#else
  void goalCompleted(
    typename ActionT::Result::SharedPtr result,
    const nav2_behavior_tree::BtStatus final_bt_status) override;
#endif

  bool initializeTaskList(ActionT::Goal::ConstSharedPtr goal);

  // (Re)creates the Groot2, ROS topic and (debug) console loggers on the
  // BtActionServer's current tree.
  void buildLoggers();

#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Nav2 after Jazzy calls goalReceived at goal admission, from the executor
  // thread, also for a goal that preempts a running one, and gives the
  // navigator no callback where a goal starts executing. So the loggers are
  // attached to the tree when it is loaded (activate), and the task list is
  // initialized from a pre-tick hook on the tree's root: the execution
  // thread, right before the first tick of each new current goal.
  void attachToTree();
  void startGoalIfNew();

  // The tree the loggers and the pre-tick hook are attached to (expired once
  // that tree is destroyed, as when BtActionServer reloads it).
  std::weak_ptr<BT::Tree::Subtree> attached_subtree_;
  // The goal whose tasks are on the blackboard.
  ActionT::Goal::ConstSharedPtr started_goal_;
#endif

  std::shared_ptr<BT::Groot2Publisher> groot_;
  std::shared_ptr<nav2_behavior_tree::RosTopicLogger> ros_topic_logger_;
  std::shared_ptr<BT::StdCoutLogger> console_logger_;

private:
  std::string task_list_blackboard_id_;
  std::string active_task_blackboard_id_;
  rclcpp::Clock::SharedPtr clock_;
  bool debug_ = false;
};

} // namespace marine_nav_bt_task_navigator

#endif