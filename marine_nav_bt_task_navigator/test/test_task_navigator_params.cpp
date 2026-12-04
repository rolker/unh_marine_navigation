// TaskNavigator's goal checker id parameters reach the blackboard.
//
// Configures a real TaskNavigator on a bare lifecycle node, as the
// bt_navigator does, and reads the BtActionServer's blackboard, which the
// tree's FollowPath nodes read {transit_goal_checker_id} and
// {survey_line_goal_checker_id} from. Configure does not load the tree
// (BtActionServer::on_activate does), so no BT plugin library is needed.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "marine_nav_bt_task_navigator/task_navigator.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "marine_nav_utilities/nav2_compat.hpp"
#include "tf2_ros/buffer.h"

using marine_nav_utilities::nav2_compat::PluginNode;

namespace
{

class TestableTaskNavigator : public marine_nav_bt_task_navigator::TaskNavigator
{
public:
  BT::Blackboard::Ptr blackboard() {return bt_action_server_->getBlackboard();}
};

class TaskNavigatorParamsTest : public ::testing::Test
{
protected:
  // Configure a navigator on a fresh node with these parameter overrides.
  bool configure(const std::string & node_name, std::vector<rclcpp::Parameter> overrides)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    node_ = std::make_shared<PluginNode>(node_name, options);
    // The tree file is only read at activate. Declaring the parameter here
    // (an override alone is not a declared parameter) makes
    // getDefaultBTFilepath skip its ament index lookup, so the test does not
    // need this package's own share directory on the ament index.
    node_->declare_parameter<std::string>("default_task_navigator_bt_xml", "unused.xml");

    nav2_core::FeedbackUtils feedback_utils;
    feedback_utils.robot_frame = "base_link";
    feedback_utils.global_frame = "map";
    feedback_utils.transform_tolerance = 0.1;
    feedback_utils.tf = std::make_shared<tf2_ros::Buffer>(node_->get_clock());

    navigator_ = std::make_unique<TestableTaskNavigator>();
    return navigator_->on_configure(
      node_, std::vector<std::string>{}, feedback_utils, &muxer_, nullptr);
  }

  std::string node_param(const std::string & name)
  {
    return node_->get_parameter(name).as_string();
  }

  std::string blackboard_value(const std::string & key)
  {
    return navigator_->blackboard()->get<std::string>(key);
  }

  void TearDown() override
  {
    navigator_.reset();
    node_.reset();
  }

  PluginNode::SharedPtr node_;
  nav2_core::NavigatorMuxer muxer_;
  std::unique_ptr<TestableTaskNavigator> navigator_;
};

TEST_F(TaskNavigatorParamsTest, UnsetIdsAreEmptyOnTheNodeAndTheBlackboard)
{
  ASSERT_TRUE(configure("task_navigator_params_unset", {}));
  EXPECT_EQ(node_param("run_tasks.transit_goal_checker_id"), "");
  EXPECT_EQ(node_param("run_tasks.survey_line_goal_checker_id"), "");
  EXPECT_EQ(blackboard_value("transit_goal_checker_id"), "");
  EXPECT_EQ(blackboard_value("survey_line_goal_checker_id"), "");
}

TEST_F(TaskNavigatorParamsTest, BothIdsReachTheBlackboard)
{
  ASSERT_TRUE(
    configure(
      "task_navigator_params_both",
      {rclcpp::Parameter("run_tasks.transit_goal_checker_id", std::string("general_goal_checker")),
        rclcpp::Parameter(
          "run_tasks.survey_line_goal_checker_id", std::string("end_gate_goal_checker"))}));
  EXPECT_EQ(blackboard_value("transit_goal_checker_id"), "general_goal_checker");
  EXPECT_EQ(blackboard_value("survey_line_goal_checker_id"), "end_gate_goal_checker");
}

TEST_F(TaskNavigatorParamsTest, OneIdSetStillConfigures)
{
  // Only warned: the controller_server rejects the empty one at goal time
  // when it has two or more goal checkers.
  ASSERT_TRUE(
    configure(
      "task_navigator_params_one",
      {rclcpp::Parameter(
          "run_tasks.survey_line_goal_checker_id", std::string("end_gate_goal_checker"))}));
  EXPECT_EQ(blackboard_value("transit_goal_checker_id"), "");
  EXPECT_EQ(blackboard_value("survey_line_goal_checker_id"), "end_gate_goal_checker");
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
