// A goal sent while another runs touches nothing of the running goal at
// admission (Nav2 after Jazzy).
//
// Nav2 after Jazzy calls the navigator's goalReceived at goal admission, from
// the executor thread, also for a goal that preempts the one the tree is
// ticking. A real TaskNavigator runs a tree that keeps RUNNING on a bare
// lifecycle node; the test holds the execution thread in onLoop (between two
// ticks), sends a second goal, and checks, while held and after the preempt:
// the tree is not reloaded, the loggers are the same instances and attached
// to the live tree, and the blackboard's task list is the first goal's until
// the preempt is processed (onPreempt), then the second goal's. Also: an
// error of BtActionServer's own reaches the goal's result.
//
// On Jazzy goalReceived runs where the goal starts executing, so there is
// nothing to test here.

#include <gtest/gtest.h>

#include "marine_nav_utilities/nav2_compat.hpp"

#if MARINE_NAV_NAV2_AFTER_JAZZY

#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "marine_nav_bt_task_navigator/task_navigator.h"
#include "marine_nav_interfaces/action/run_tasks.hpp"
#include "marine_nav_tasks/task_list.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"

using marine_nav_utilities::nav2_compat::PluginNode;
using RunTasks = marine_nav_interfaces::action::RunTasks;
using namespace std::chrono_literals;

namespace
{

// A tree that keeps running until the goal is preempted, canceled or the
// server deactivated: BT.CPP built-in nodes only, so no plugin library.
constexpr char kTreeXml[] =
  R"(<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <KeepRunningUntilFailure>
      <AlwaysSuccess/>
    </KeepRunningUntilFailure>
  </BehaviorTree>
</root>
)";

class HoldableTaskNavigator : public marine_nav_bt_task_navigator::TaskNavigator
{
public:
  BT::Blackboard::Ptr blackboard() {return bt_action_server_->getBlackboard();}
  std::shared_ptr<BT::Tree::Subtree> liveTree()
  {
    const BT::Tree & tree = bt_action_server_->getTree();
    return tree.subtrees.empty() ? nullptr : tree.subtrees.front();
  }
  std::shared_ptr<BT::Tree::Subtree> attachedTree() {return attached_subtree_.lock();}
  std::weak_ptr<void> groot() const {return groot_;}
  std::weak_ptr<void> rosTopicLogger() const {return ros_topic_logger_;}
  std::weak_ptr<void> consoleLogger() const {return console_logger_;}

  void hold(bool on)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      hold_ = on;
    }
    cv_.notify_all();
  }

  int loops()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return loops_;
  }

  // Waits until the execution thread has entered onLoop more than `after`
  // times (and, if held, is waiting there).
  bool waitForLoop(int after, std::chrono::seconds timeout = 10s)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [&] {return loops_ > after;});
  }

protected:
  void onLoop() override
  {
    TaskNavigator::onLoop();
    std::unique_lock<std::mutex> lock(mutex_);
    ++loops_;
    cv_.notify_all();
    cv_.wait(lock, [this] {return !hold_;});
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool hold_ = false;
  int loops_ = 0;
};

class TaskNavigatorPreemptTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dir_ = std::filesystem::temp_directory_path() /
      ("test_task_navigator_preempt_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir_);
    tree_file_ = (dir_ / "keep_running.xml").string();
    std::ofstream(tree_file_) << kTreeXml;
    ns_ = "/test_task_navigator_preempt_" + std::to_string(::getpid());
  }

  void start(bool always_reload_bt_xml)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("bt_search_directories", std::vector<std::string>{dir_.string()}),
        rclcpp::Parameter("always_reload_bt_xml", always_reload_bt_xml),
        rclcpp::Parameter("run_tasks.debug", true)});
    node_ = std::make_shared<PluginNode>("bt_navigator", ns_, options);
    node_->declare_parameter<std::string>("default_task_navigator_bt_xml", tree_file_);

    nav2_core::FeedbackUtils feedback_utils;
    feedback_utils.robot_frame = "base_link";
    feedback_utils.global_frame = "map";
    feedback_utils.transform_tolerance = 0.1;
    feedback_utils.tf = std::make_shared<tf2_ros::Buffer>(node_->get_clock());

    navigator_ = std::make_unique<HoldableTaskNavigator>();
    ASSERT_TRUE(
      navigator_->on_configure(
        node_, std::vector<std::string>{}, feedback_utils, &muxer_, nullptr));
    ASSERT_TRUE(navigator_->on_activate());

    client_node_ = std::make_shared<rclcpp::Node>("preempt_client", ns_);
    client_ = rclcpp_action::create_client<RunTasks>(client_node_, "run_tasks");
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());
    executor_->add_node(client_node_);
    spin_thread_ = std::thread([this] {executor_->spin();});
    ASSERT_TRUE(client_->wait_for_action_server(10s));
  }

  // Sends a goal of one task and waits for the server's answer.
  bool sendGoal(const std::string & task_id)
  {
    RunTasks::Goal goal;
    marine_nav_interfaces::msg::TaskInformation task;
    task.id = task_id;
    task.type = "hover";
    goal.tasks.push_back(task);
    auto handle = client_->async_send_goal(goal).get();
    if (handle) {
      handles_.push_back(handle);
    }
    return handle != nullptr;
  }

  // The navigator owns its loggers alone, so a logger it rebuilt has expired
  // (a pointer comparison could match a new one at the freed address).
  static bool same(const std::weak_ptr<void> & before, const std::weak_ptr<void> & now)
  {
    return !before.expired() && before.lock() == now.lock();
  }

  std::vector<std::string> taskIds()
  {
    std::vector<std::string> ids;
    std::shared_ptr<marine_nav_tasks::TaskList> task_list;
    if (navigator_->blackboard()->get("task_list", task_list) && task_list) {
      for (const auto & t : task_list->taskMessages()) {
        ids.push_back(t.id);
      }
    }
    return ids;
  }

  bool waitForTaskIds(const std::vector<std::string> & ids, std::chrono::seconds timeout = 10s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (taskIds() == ids) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  void TearDown() override
  {
    if (navigator_) {
      navigator_->hold(false);
      navigator_->on_deactivate();  // ends a running goal
      navigator_->on_cleanup();
    }
    if (executor_) {
      executor_->cancel();
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    handles_.clear();
    client_.reset();
    client_node_.reset();
    executor_.reset();
    navigator_.reset();
    node_.reset();
    std::filesystem::remove_all(dir_);
  }

  // The preempt scenario; `always_reload_bt_xml` makes BtActionServer reload
  // the tree whenever it is asked to load one.
  void preemptWhileRunning(bool always_reload_bt_xml)
  {
    start(always_reload_bt_xml);

    // Goal 1 runs; hold its execution thread between two ticks.
    navigator_->hold(true);
    ASSERT_TRUE(sendGoal("first"));
    ASSERT_TRUE(navigator_->waitForLoop(0));
    EXPECT_EQ(taskIds(), std::vector<std::string>{"first"});
    const auto live = navigator_->liveTree();
    ASSERT_NE(live, nullptr);
    EXPECT_EQ(navigator_->attachedTree(), live);
    const auto groot = navigator_->groot();
    const auto ros_topic_logger = navigator_->rosTopicLogger();
    const auto console_logger = navigator_->consoleLogger();
    ASSERT_FALSE(groot.expired());
    ASSERT_FALSE(ros_topic_logger.expired());
    ASSERT_FALSE(console_logger.expired());

    // Goal 2 is admitted while goal 1's tree is mid-run: nothing changes.
    ASSERT_TRUE(sendGoal("second"));
    EXPECT_EQ(taskIds(), std::vector<std::string>{"first"})
      << "goal admission changed the running goal's task list";
    EXPECT_EQ(navigator_->liveTree(), live) << "goal admission reloaded the running tree";
    EXPECT_TRUE(same(groot, navigator_->groot()))
      << "goal admission rebuilt the Groot2 publisher";
    EXPECT_TRUE(same(ros_topic_logger, navigator_->rosTopicLogger()))
      << "goal admission rebuilt the ROS topic logger";
    EXPECT_TRUE(same(console_logger, navigator_->consoleLogger()))
      << "goal admission rebuilt the console logger";
    EXPECT_EQ(navigator_->attachedTree(), navigator_->liveTree());

    // Release: the next loop processes the preempt (onPreempt), between ticks.
    navigator_->hold(false);
    EXPECT_TRUE(waitForTaskIds({"second"}));
    const int loops = navigator_->loops();
    ASSERT_TRUE(navigator_->waitForLoop(loops));  // goal 2 is ticking
    EXPECT_EQ(navigator_->liveTree(), live) << "the preempt reloaded the tree";
    EXPECT_EQ(navigator_->attachedTree(), live) << "the loggers are not on the live tree";
    EXPECT_TRUE(same(groot, navigator_->groot()));
    EXPECT_TRUE(same(ros_topic_logger, navigator_->rosTopicLogger()));
    EXPECT_TRUE(same(console_logger, navigator_->consoleLogger()));
  }

  std::filesystem::path dir_;
  std::string tree_file_;
  std::string ns_;
  PluginNode::SharedPtr node_;
  nav2_core::NavigatorMuxer muxer_;
  std::unique_ptr<HoldableTaskNavigator> navigator_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<RunTasks>::SharedPtr client_;
  std::vector<rclcpp_action::ClientGoalHandle<RunTasks>::SharedPtr> handles_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
};

TEST_F(TaskNavigatorPreemptTest, PreemptingGoalTouchesNothingAtAdmission)
{
  preemptWhileRunning(false);
}

TEST_F(TaskNavigatorPreemptTest, PreemptingGoalDoesNotReloadTheTreeWithAlwaysReload)
{
  preemptWhileRunning(true);
}

// With the tree loaded once (activate), the pre-tick hook puts the goal's
// tasks on the blackboard before its first tick: the loggers and hook from
// activate stay attached, and onLoop never has to catch up.
TEST_F(TaskNavigatorPreemptTest, FirstGoalUsesTheTreeAttachedAtActivate)
{
  start(false);
  const auto at_activate = navigator_->liveTree();
  ASSERT_NE(at_activate, nullptr);
  EXPECT_EQ(navigator_->attachedTree(), at_activate);
  const auto groot = navigator_->groot();

  navigator_->hold(true);
  ASSERT_TRUE(sendGoal("first"));
  ASSERT_TRUE(navigator_->waitForLoop(0));
  EXPECT_EQ(taskIds(), std::vector<std::string>{"first"});
  EXPECT_EQ(navigator_->liveTree(), at_activate);
  EXPECT_EQ(navigator_->attachedTree(), at_activate);
  EXPECT_TRUE(same(groot, navigator_->groot()));
}

// An error of BtActionServer's own reaches the result (goalCompleted calls
// populateInternalError): a tree that does not load.
TEST_F(TaskNavigatorPreemptTest, InternalErrorReachesTheResult)
{
  start(false);
  RunTasks::Goal goal;
  goal.behavior_tree = (dir_ / "missing.xml").string();
  auto handle = client_->async_send_goal(goal).get();
  ASSERT_NE(handle, nullptr);
  auto result_future = client_->async_get_result(handle);
  ASSERT_EQ(result_future.wait_for(10s), std::future_status::ready);
  const auto result = result_future.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, RunTasks::Result::FAILED_TO_LOAD_BEHAVIOR_TREE);
  EXPECT_FALSE(result.result->error_msg.empty());
}

}  // namespace

#else  // Nav2 Jazzy

TEST(TaskNavigatorPreemptTest, NotApplicableOnJazzy)
{
  GTEST_SKIP() << "goalReceived runs where the goal starts executing on Nav2 Jazzy";
}

#endif

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
#if MARINE_NAV_NAV2_AFTER_JAZZY
  rclcpp::init(argc, argv);
#endif
  const int result = RUN_ALL_TESTS();
#if MARINE_NAV_NAV2_AFTER_JAZZY
  rclcpp::shutdown();
#endif
  return result;
}
