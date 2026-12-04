// The installed run_tasks.xml fits what bt_navigator registers: Nav2's
// built-in BT plugins plus marine_nav_behavior_tree's (the plugin_lib_names
// the vessel configurations give). A node or port Nav2 renamed or removed, or
// a blackboard entry two ports use with different types, fails here instead
// of at the navigator's activation, where BT.CPP checks the same three things
// (the node types when the tree is registered, the rest when it is created;
// creating it here would need every server the tree talks to).

#include <gtest/gtest.h>
#include <tinyxml2.h>

#include <map>
#include <set>
#include <string>
#include <typeindex>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "nav2_behavior_tree/plugins_list.hpp"
#include "nav2_util/string_utils.hpp"

namespace
{

BT::BehaviorTreeFactory & factory()
{
  static BT::BehaviorTreeFactory f;
  static bool loaded = false;
  if (!loaded) {
    loaded = true;
    std::vector<std::string> libs =
      nav2_util::split(nav2::details::BT_BUILTIN_PLUGINS, ';');
    libs.push_back("marine_nav_behavior_tree_bt_plugins");
    for (const auto & lib : libs) {
      f.registerFromPlugin(BT::SharedLibrary::getOSName(lib));
    }
  }
  return f;
}

// "{key}" -> "key"; anything else (a literal) -> "".
std::string blackboardKey(const std::string & value)
{
  if (value.size() > 2 && value.front() == '{' && value.back() == '}') {
    return value.substr(1, value.size() - 2);
  }
  return "";
}

struct Use
{
  std::type_index type;
  std::string where;
};

void walk(
  const tinyxml2::XMLElement * el, const std::string & tree,
  std::vector<std::string> & errors, std::map<std::string, std::vector<Use>> & uses)
{
  for (; el != nullptr; el = el->NextSiblingElement()) {
    const std::string id = el->Name();
    const std::string where = tree + ":" + std::to_string(el->GetLineNum()) + " <" + id + ">";
    if (id != "SubTree") {
      const auto & manifests = factory().manifests();
      const auto it = manifests.find(id);
      if (it == manifests.end()) {
        errors.push_back(where + ": unknown node type");
      } else {
        for (auto a = el->FirstAttribute(); a != nullptr; a = a->Next()) {
          const std::string name = a->Name();
          if (name == "name" || name == "ID" || name.rfind('_', 0) == 0) {
            continue;  // BT.CPP's own attributes (name, _skipIf, ...)
          }
          const auto port = it->second.ports.find(name);
          if (port == it->second.ports.end()) {
            errors.push_back(where + ": no port " + name);
            continue;
          }
          const std::string key = blackboardKey(a->Value());
          const std::type_index type = port->second.type();
          if (!key.empty() && type != typeid(BT::AnyTypeAllowed)) {
            uses[key].push_back({type, where + " " + name});
          }
        }
      }
    }
    walk(el->FirstChildElement(), tree, errors, uses);
  }
}

}  // namespace

TEST(RunTasksXml, EveryNodeTypeIsRegistered)
{
  try {
    factory().registerBehaviorTreeFromFile(RUN_TASKS_XML);
  } catch (const std::exception & e) {
    FAIL() << RUN_TASKS_XML << ": " << e.what();
  }
  EXPECT_FALSE(factory().registeredBehaviorTrees().empty());
}

TEST(RunTasksXml, EveryPortExistsAndEachEntryHasOneType)
{
  tinyxml2::XMLDocument doc;
  ASSERT_EQ(doc.LoadFile(RUN_TASKS_XML), tinyxml2::XML_SUCCESS) << RUN_TASKS_XML;
  std::vector<std::string> errors;
  int trees = 0;
  for (auto bt = doc.RootElement()->FirstChildElement("BehaviorTree"); bt != nullptr;
    bt = bt->NextSiblingElement("BehaviorTree"))
  {
    ++trees;
    // Blackboard keys are per tree (SubTrees remap them explicitly).
    std::map<std::string, std::vector<Use>> uses;
    walk(bt->FirstChildElement(), bt->Attribute("ID"), errors, uses);
    for (const auto & [key, list] : uses) {
      for (const auto & use : list) {
        if (use.type != list.front().type) {
          errors.push_back(
            "{" + key + "}: " + BT::demangle(list.front().type) + " at " + list.front().where +
            " but " + BT::demangle(use.type) + " at " + use.where);
        }
      }
    }
  }
  EXPECT_GT(trees, 0);
  for (const auto & e : errors) {
    ADD_FAILURE() << e;
  }
}
