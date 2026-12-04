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
private:
  std::string task_list_blackboard_id_;
  std::string active_task_blackboard_id_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<BT::Groot2Publisher> groot_;
  std::shared_ptr<nav2_behavior_tree::RosTopicLogger> ros_topic_logger_;
  bool debug_ = false;
  std::shared_ptr<BT::StdCoutLogger> console_logger_;

};

} // namespace marine_nav_bt_task_navigator

#endif