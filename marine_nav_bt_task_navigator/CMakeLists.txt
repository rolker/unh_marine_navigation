cmake_minimum_required(VERSION 3.14.4)

project(marine_nav_bt_task_navigator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(marine_nav_behavior_tree REQUIRED)
find_package(marine_nav_interfaces REQUIRED)
find_package(marine_nav_tasks REQUIRED)
find_package(marine_nav_utilities REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/task_navigator.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  ${nav2_core_INCLUDE_DIRS}
)

# nav2_core exports no CMake target on Nav2 Jazzy (header-only, include dirs
# and its dependencies' libraries only) and only its target after Jazzy, so
# both the target and the classic variables are used, as
# ament_target_dependencies did.
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${nav2_core_TARGETS}
  ${nav2_core_LIBRARIES}
  ${marine_nav_interfaces_TARGETS}
  marine_nav_behavior_tree::marine_nav_behavior_tree
  marine_nav_tasks::marine_nav_tasks
  marine_nav_utilities::marine_nav_utilities
  ${nav2_util_TARGETS}
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

# ament_index_cpp: task_navigator.cpp finds its share directory with it on
# Jazzy (nav2's wrapper after Jazzy).
target_link_libraries(${PROJECT_NAME} PRIVATE ${ament_index_cpp_TARGETS})


pluginlib_export_plugin_description_file(nav2_core navigator_plugin.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# run_tasks.xml is written for Nav2 Jazzy. For Nav2 after Jazzy (the one with
# nav2_ros_common, the same switch as marine_nav_utilities/nav2_compat.hpp)
# the installed copy is generated with that Nav2's names, or the navigator
# fails to activate:
#   - the IsPathValid condition became the ValidatePath action (Nav2 #5991:
#     same IsPathValid service, and the path and server_timeout ports used
#     here): "Unknown node type: IsPathValid";
#   - RemovePassedGoals has no global_frame port (the goals' own frames are
#     used); the tree gives it empty, which on Jazzy means the node's
#     parameter: "a port with name [global_frame] is found in the XML". Its
#     Groot TreeNodesModel entry drops the port too.
set(run_tasks_xml_src "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/run_tasks.xml")
find_package(nav2_ros_common QUIET)
if(nav2_ros_common_FOUND)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${run_tasks_xml_src}")
  file(READ "${run_tasks_xml_src}" run_tasks_xml)
  string(REPLACE "<IsPathValid " "<ValidatePath " run_tasks_xml "${run_tasks_xml}")
  # The TreeNodesModel entry (for Groot).
  string(REPLACE
    "    <Condition ID=\"IsPathValid\">\n      <input_port name=\"path\"> Path to validate </input_port>\n      <input_port name=\"server_timeout\"> Server timeout </input_port>\n    </Condition>"
    "    <Action ID=\"ValidatePath\">\n      <input_port name=\"path\"> Path to validate </input_port>\n      <input_port name=\"server_timeout\"> Server timeout </input_port>\n    </Action>"
    run_tasks_xml "${run_tasks_xml}")
  string(REGEX REPLACE "(<RemovePassedGoals [^>]*)\n *global_frame=\"\"" "\\1"
    run_tasks_xml "${run_tasks_xml}")
  # Its TreeNodesModel entry (for Groot).
  string(REPLACE
    "      <input_port name=\"radius\">Radius tolerance on a goal to consider it passed</input_port>\n      <input_port name=\"global_frame\">Global frame</input_port>\n"
    "      <input_port name=\"radius\">Radius tolerance on a goal to consider it passed</input_port>\n"
    run_tasks_xml "${run_tasks_xml}")
  # The RemovePassedGoals model entry, to check it lost global_frame.
  set(remove_passed_goals_model "")
  string(FIND "${run_tasks_xml}" "<Action ID=\"RemovePassedGoals\">" model_start)
  if(model_start GREATER -1)
    string(SUBSTRING "${run_tasks_xml}" ${model_start} -1 remove_passed_goals_model)
    string(FIND "${remove_passed_goals_model}" "</Action>" model_end)
    string(SUBSTRING "${remove_passed_goals_model}" 0 ${model_end} remove_passed_goals_model)
  endif()
  if(run_tasks_xml MATCHES "IsPathValid" OR
    run_tasks_xml MATCHES "<RemovePassedGoals [^>]*global_frame=" OR
    remove_passed_goals_model MATCHES "global_frame")
    message(FATAL_ERROR
      "behavior_trees/run_tasks.xml: an IsPathValid or a RemovePassedGoals global_frame "
      "this CMakeLists.txt does not rewrite for Nav2 after Jazzy; extend the replacements above")
  endif()
  set(run_tasks_xml_installed "${CMAKE_CURRENT_BINARY_DIR}/behavior_trees/run_tasks.xml")
  file(WRITE "${run_tasks_xml_installed}" "${run_tasks_xml}")
  install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME}
    PATTERN run_tasks.xml EXCLUDE)
  install(FILES "${run_tasks_xml_installed}"
    DESTINATION share/${PROJECT_NAME}/behavior_trees)
else()
  set(run_tasks_xml_installed "${run_tasks_xml_src}")
  install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # run_tasks.xml passes the navigator's goal checker ids to both FollowPath
  # nodes (reads the XML and task_navigator.cpp; no ROS needed).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_run_tasks_goal_checker_ports
    test/test_run_tasks_goal_checker_ports.py)

  # The installed run_tasks.xml names only node types and ports Nav2's
  # built-in BT plugins and marine_nav_behavior_tree_bt_plugins register,
  # and gives each blackboard entry one type.
  find_package(behaviortree_cpp REQUIRED)
  find_package(nav2_behavior_tree REQUIRED)
  find_package(nav2_util REQUIRED)
  find_package(tinyxml2 REQUIRED)
  ament_add_gtest(test_run_tasks_loads test/test_run_tasks_loads.cpp)
  if(TARGET test_run_tasks_loads)
    target_compile_definitions(test_run_tasks_loads PRIVATE
      RUN_TASKS_XML="${run_tasks_xml_installed}")
    # nav2_behavior_tree has no CMake target on Nav2 Jazzy: its variables too.
    target_include_directories(test_run_tasks_loads PRIVATE ${nav2_behavior_tree_INCLUDE_DIRS})
    target_link_libraries(test_run_tasks_loads
      ${behaviortree_cpp_TARGETS}
      ${nav2_behavior_tree_TARGETS}
      ${nav2_behavior_tree_LIBRARIES}
      ${nav2_util_TARGETS}
      tinyxml2::tinyxml2
    )
  endif()

  # TaskNavigator::configure puts the goal checker id parameters on the
  # blackboard (a real navigator on a bare lifecycle node).
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(tf2_ros REQUIRED)
  ament_add_gtest(test_task_navigator_params test/test_task_navigator_params.cpp)
  if(TARGET test_task_navigator_params)
    target_link_libraries(test_task_navigator_params
      ${PROJECT_NAME}
      rclcpp_lifecycle::rclcpp_lifecycle
      tf2_ros::tf2_ros
    )
  endif()

  # A goal sent while another runs touches neither the running tree, its
  # loggers nor the task list at admission (Nav2 after Jazzy; skipped on
  # Jazzy). A real navigator and action server on a bare lifecycle node.
  find_package(rclcpp_action REQUIRED)
  ament_add_gtest(test_task_navigator_preempt test/test_task_navigator_preempt.cpp
    TIMEOUT 120)
  if(TARGET test_task_navigator_preempt)
    target_link_libraries(test_task_navigator_preempt
      ${PROJECT_NAME}
      rclcpp_action::rclcpp_action
      rclcpp_lifecycle::rclcpp_lifecycle
      tf2_ros::tf2_ros
    )
  endif()
endif()

ament_package()

