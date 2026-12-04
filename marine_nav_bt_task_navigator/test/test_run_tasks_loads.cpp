// The installed run_tasks.xml loads in a factory that has what bt_navigator
// registers: Nav2's built-in BT plugins plus marine_nav_behavior_tree's
// (the plugin_lib_names the vessel configurations give). BT.CPP checks every
// node type when the tree is registered, so a node Nav2 renamed or removed
// fails here instead of at the navigator's activation.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "nav2_behavior_tree/plugins_list.hpp"
#include "nav2_util/string_utils.hpp"

TEST(RunTasksXml, EveryNodeTypeIsRegistered)
{
  BT::BehaviorTreeFactory factory;
  std::vector<std::string> libs =
    nav2_util::split(nav2::details::BT_BUILTIN_PLUGINS, ';');
  libs.push_back("marine_nav_behavior_tree_bt_plugins");
  for (const auto & lib : libs) {
    ASSERT_NO_THROW(factory.registerFromPlugin(BT::SharedLibrary::getOSName(lib))) << lib;
  }

  try {
    factory.registerBehaviorTreeFromFile(RUN_TASKS_XML);
  } catch (const std::exception & e) {
    FAIL() << RUN_TASKS_XML << ": " << e.what();
  }
  EXPECT_FALSE(factory.registeredBehaviorTrees().empty());
}
