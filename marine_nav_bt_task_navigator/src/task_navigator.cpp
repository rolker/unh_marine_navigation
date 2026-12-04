#include "marine_nav_bt_task_navigator/task_navigator.h"
#include "marine_nav_tasks/task.h"
#include "marine_nav_tasks/task_list.h"
#include "marine_nav_behavior_tree/bt_types.h"
#include "marine_nav_utilities/nav2_compat.hpp"

#if !MARINE_NAV_NAV2_AFTER_JAZZY
#include "ament_index_cpp/get_package_share_directory.hpp"
#endif

namespace nav2_compat = marine_nav_utilities::nav2_compat;

namespace
{

// ament_index_cpp::get_package_share_directory is deprecated after Jazzy
// (get_package_share_path); nav2's wrapper (nav2_ros_common/node_utils.hpp,
// through the shim) picks whichever rclcpp has.
std::string packageShareDirectory(const std::string & package_name)
{
#if MARINE_NAV_NAV2_AFTER_JAZZY
  return nav2::get_package_share_directory(package_name);
#else
  return ament_index_cpp::get_package_share_directory(package_name);
#endif
}

}  // namespace

namespace marine_nav_bt_task_navigator
{

using marine_nav_tasks::TaskList;

bool TaskNavigator::configure(
  nav2_compat::PluginNode::WeakPtr parent_node,
  std::shared_ptr<nav2_util::OdomSmoother> odom_smoother)
{
  auto node = parent_node.lock();
  RCLCPP_INFO_STREAM(node->get_logger(), "Configuring TaskNavigator");

  nav2_compat::declare_parameter_if_not_declared(
    node, getName()+".task_list_blackboard_id", rclcpp::ParameterValue(std::string("task_list")));
  task_list_blackboard_id_ = node->get_parameter(getName()+".task_list_blackboard_id").as_string();

  nav2_compat::declare_parameter_if_not_declared(
    node, getName()+".active_task_blackboard_id", rclcpp::ParameterValue(std::string("active_task_id")));
  active_task_blackboard_id_ = node->get_parameter(getName()+".active_task_blackboard_id").as_string();

  nav2_compat::declare_parameter_if_not_declared(
    node, getName()+".debug", rclcpp::ParameterValue(false));
  debug_ = node->get_parameter(getName()+".debug").as_bool();

  // Vehicle deceleration capability (m/s^2, < 0) used by PredictStoppingPose to
  // project the Hover stop point. Seeded onto the blackboard below so the BT
  // node can read it via {default_deceleration}. Default is boat-realistic;
  // per-hull overrides live in each platform's navigator params.
  nav2_compat::declare_parameter_if_not_declared(
    node, getName()+".default_deceleration", rclcpp::ParameterValue(-0.45));
  const double default_deceleration =
    node->get_parameter(getName()+".default_deceleration").as_double();

  // Goal checker selection for the FollowPath nodes in run_tasks.xml, seeded
  // onto the blackboard below: {transit_goal_checker_id} for every
  // NavigateThroughWaypoints (the lead-in to a survey line, gotos and a hover's
  // approach) and {survey_line_goal_checker_id} for every survey line
  // (SurveyLine). Empty (the default) is what the tree passed before:
  // the controller_server then uses its only goal checker, so a config listing
  // a single goal_checker_plugins entry works unchanged. A controller_server
  // that lists two or more checkers needs BOTH ids set, because it rejects an
  // empty id once it has a choice to make (the FollowPath goal is aborted).
  // Typical: survey_line_goal_checker_id = the end-gate checker
  // (marine_nav_crabbing_path_follower::EndGateGoalChecker), and
  // transit_goal_checker_id = the general SimpleGoalChecker.
  nav2_compat::declare_parameter_if_not_declared(
    node, getName() + ".transit_goal_checker_id", rclcpp::ParameterValue(std::string("")));
  const std::string transit_goal_checker_id =
    node->get_parameter(getName() + ".transit_goal_checker_id").as_string();
  nav2_compat::declare_parameter_if_not_declared(
    node, getName() + ".survey_line_goal_checker_id", rclcpp::ParameterValue(std::string("")));
  const std::string survey_line_goal_checker_id =
    node->get_parameter(getName() + ".survey_line_goal_checker_id").as_string();
  if (transit_goal_checker_id.empty() != survey_line_goal_checker_id.empty()) {
    RCLCPP_WARN(
      node->get_logger(),
      "TaskNavigator: only one of %s.transit_goal_checker_id ('%s') and "
      "%s.survey_line_goal_checker_id ('%s') is set; with two or more "
      "goal_checker_plugins the controller_server rejects the empty one",
      getName().c_str(), transit_goal_checker_id.c_str(),
      getName().c_str(), survey_line_goal_checker_id.c_str());
  }
  RCLCPP_INFO(
    node->get_logger(),
    "TaskNavigator: goal checkers: transit '%s', survey line '%s' (empty = the "
    "controller_server's only checker)",
    transit_goal_checker_id.c_str(), survey_line_goal_checker_id.c_str());

  clock_ = node->get_clock();

  marine_nav_behavior_tree::registerJsonDefinitions();

  auto bt_node = bt_action_server_->getBlackboard()->get<nav2_compat::BtNode::SharedPtr>("node");
  if (!bt_node) {
    RCLCPP_ERROR(node->get_logger(), "TaskNavigator: Failed to get node from blackboard");
    return false;
  }

  bt_action_server_->getBlackboard()->set("robot_frame", feedback_utils_.robot_frame);
  bt_action_server_->getBlackboard()->set("global_frame", feedback_utils_.global_frame);
  bt_action_server_->getBlackboard()->set("default_deceleration", default_deceleration);
  bt_action_server_->getBlackboard()->set("transit_goal_checker_id", transit_goal_checker_id);
  bt_action_server_->getBlackboard()->set(
    "survey_line_goal_checker_id", survey_line_goal_checker_id);

  return true;
}

bool TaskNavigator::activate()
{
  RCLCPP_INFO_STREAM(logger_, "Activating TaskNavigator");
#if MARINE_NAV_NAV2_AFTER_JAZZY
  // BtActionServer::on_activate has just loaded the default tree, and no goal
  // is executing.
  started_goal_.reset();
  attachToTree();
#endif
  return true;
}

std::string TaskNavigator::getDefaultBTFilepath(nav2_compat::PluginNode::WeakPtr parent_node)
{
  std::string default_bt_xml_filename;
  auto node = parent_node.lock();

  if (!node->has_parameter("default_task_navigator_bt_xml")) {
    std::string pkg_share_dir =
      packageShareDirectory("marine_nav_bt_task_navigator");
    node->declare_parameter<std::string>(
      "default_task_navigator_bt_xml",
      pkg_share_dir +
      "/behavior_trees/run_tasks.xml");
  }

  node->get_parameter("default_task_navigator_bt_xml", default_bt_xml_filename);

  RCLCPP_INFO_STREAM(node->get_logger(), "TaskNavigator: Default BT XML file: " << default_bt_xml_filename);

  return default_bt_xml_filename;
}

bool TaskNavigator::goalReceived(ActionT::Goal::ConstSharedPtr goal)
{
  RCLCPP_INFO_STREAM(logger_, "TaskNavigator: Received goal: " << goal->tasks.size() << " tasks");

#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Called at goal admission (SimpleActionServer::handle_goal), from the
  // executor thread, also for a goal that preempts the one the tree is
  // ticking. Validate only, and touch neither the tree, the loggers nor the
  // blackboard: BtActionServer loads the tree (on_activate, and
  // executeCallback for the goal's behavior_tree), activate() attached the
  // loggers, and the task list is initialized where the goal starts
  // executing (startGoalIfNew, or onPreempt for a preempting goal).
  return true;
#else
  // Jazzy calls this from executeCallback, where the goal starts executing.
  if(!bt_action_server_->loadBehaviorTree())
  {
    RCLCPP_ERROR(logger_, "Failed to load behavior tree");
    return false;
  }
  buildLoggers();

  return initializeTaskList(goal);
#endif
}

void TaskNavigator::buildLoggers()
{
  groot_.reset();
  groot_ = std::make_shared<BT::Groot2Publisher>(bt_action_server_->getTree());

  ros_topic_logger_.reset();
  auto bt_node = bt_action_server_->getBlackboard()->get<nav2_compat::BtNode::SharedPtr>("node");
  if (bt_node) {
    ros_topic_logger_ = std::make_shared<nav2_behavior_tree::RosTopicLogger>(
      bt_node, bt_action_server_->getTree());
  }

  if(debug_)
  {
    RCLCPP_INFO(logger_, "Logging to console");
    console_logger_ = std::make_shared<BT::StdCoutLogger>(bt_action_server_->getTree());
  }
}

#if MARINE_NAV_NAV2_AFTER_JAZZY
void TaskNavigator::attachToTree()
{
  const BT::Tree & tree = bt_action_server_->getTree();
  buildLoggers();
  attached_subtree_.reset();
  if (tree.subtrees.empty() || !tree.rootNode()) {
    return;
  }
  attached_subtree_ = tree.subtrees.front();
  // Runs in the execution thread before every tick of the root that is not
  // already complete, so before the first tick of each goal. IDLE lets the
  // tick proceed. (A Groot2 breakpoint set on the root replaces this hook;
  // onLoop then initializes the goal's tasks after its first tick.)
  tree.rootNode()->setPreTickFunction(
    [this](BT::TreeNode &) {
      startGoalIfNew();
      return BT::NodeStatus::IDLE;
    });
}

void TaskNavigator::startGoalIfNew()
{
  auto goal = bt_action_server_->getCurrentGoal();
  if (goal && goal != started_goal_) {
    initializeTaskList(goal);
    started_goal_ = goal;
  }
}
#endif

void TaskNavigator::onLoop()
{
#if MARINE_NAV_NAV2_AFTER_JAZZY
  {
    // BtActionServer::executeCallback reloads the tree before the first tick
    // when always_reload_bt_xml is set or the goal names another tree. That
    // tree has neither the loggers nor the pre-tick hook, so its first tick
    // ran without them: attach them now, between ticks.
    const BT::Tree & tree = bt_action_server_->getTree();
    if (!tree.subtrees.empty() && attached_subtree_.lock() != tree.subtrees.front()) {
      RCLCPP_WARN(
        logger_, "TaskNavigator: the behavior tree was reloaded for this goal; its loggers and "
        "task list are set up after its first tick");
      attachToTree();
      startGoalIfNew();
    }
  }
#endif
  auto feedback_msg = std::make_shared<ActionT::Feedback>();
  auto blackboard = bt_action_server_->getBlackboard();

  auto current_nav_task = blackboard->getEntry(active_task_blackboard_id_);
  if(current_nav_task && current_nav_task->value.isString())
    feedback_msg->feedback.current_navigation_task = current_nav_task->value.cast<std::string>();

  auto task_list_entry = blackboard->getEntry(task_list_blackboard_id_);
  if(task_list_entry)
  {
    auto task_list = task_list_entry->value.cast<std::shared_ptr<TaskList> >();
    if(task_list)
    {
      feedback_msg->feedback.tasks = task_list->taskMessages();
    }
  }
  bt_action_server_->publishFeedback(feedback_msg);

  if (ros_topic_logger_) {
    ros_topic_logger_->flush();
  }
}

void TaskNavigator::onPreempt(typename ActionT::Goal::ConstSharedPtr goal)
{
  RCLCPP_INFO_STREAM(logger_, "TaskNavigator: Preempting goal");
  if(!initializeTaskList(goal))
  {
    bt_action_server_->terminatePendingGoal();
  }
  bt_action_server_->acceptPendingGoal();
#if MARINE_NAV_NAV2_AFTER_JAZZY
  // Its tasks are on the blackboard: the pre-tick hook leaves it.
  started_goal_ = goal;
#endif
}

#if MARINE_NAV_NAV2_AFTER_JAZZY
void TaskNavigator::goalCompleted(
  typename ActionT::Result::SharedPtr result,
  nav2_behavior_tree::BtStatus & /*final_bt_status*/)
#else
void TaskNavigator::goalCompleted(
  typename ActionT::Result::SharedPtr result,
  const nav2_behavior_tree::BtStatus final_bt_status)
#endif
{
  auto blackboard = bt_action_server_->getBlackboard();
  auto task_list_entry = blackboard->getEntry("task_list");
  if(task_list_entry)
  {
    auto task_list = task_list_entry->value.cast<std::shared_ptr<TaskList> >();
    if(task_list)
      result->tasks = task_list->taskMessages();
  }
}

bool TaskNavigator::initializeTaskList(ActionT::Goal::ConstSharedPtr goal)
{
  RCLCPP_INFO_STREAM(logger_, "TaskNavigator: Initializing task list");
  auto blackboard = bt_action_server_->getBlackboard();
  if(goal->tasks.empty())
    blackboard->set(task_list_blackboard_id_, std::shared_ptr<TaskList>());
  else
  {
    std::shared_ptr<TaskList> task_list;
    blackboard->get(task_list_blackboard_id_, task_list);
    if(!task_list)
    {
      task_list = std::make_shared<TaskList>();
    }
    task_list->update(goal->tasks, clock_);
    blackboard->set(task_list_blackboard_id_, task_list);
  }

  return true;
}

} // namespace marine_nav_bt_task_navigator

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(marine_nav_bt_task_navigator::TaskNavigator, nav2_core::NavigatorBase)
