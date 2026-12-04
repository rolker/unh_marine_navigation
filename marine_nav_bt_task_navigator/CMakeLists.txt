cmake_minimum_required(VERSION 3.14.4)

project(marine_nav_bt_task_navigator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_core REQUIRED)
find_package(marine_nav_behavior_tree REQUIRED)
find_package(marine_nav_interfaces REQUIRED)
find_package(marine_nav_tasks REQUIRED)
find_package(marine_nav_utilities REQUIRED)
find_package(rclcpp REQUIRED)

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

# nav2_core_TARGETS: Rolling's nav2_core exports only its target (the
# _INCLUDE_DIRS / _LIBRARIES variables are empty there); the variables are
# kept for Jazzy.
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${nav2_core_TARGETS}
  ${nav2_core_LIBRARIES}
  ${marine_nav_interfaces_TARGETS}
  marine_nav_behavior_tree::marine_nav_behavior_tree
  marine_nav_tasks::marine_nav_tasks
  marine_nav_utilities::marine_nav_utilities
  rclcpp::rclcpp
)


pluginlib_export_plugin_description_file(nav2_core navigator_plugin.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # run_tasks.xml passes the navigator's goal checker ids to both FollowPath
  # nodes (reads the XML and task_navigator.cpp; no ROS needed).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_run_tasks_goal_checker_ports
    test/test_run_tasks_goal_checker_ports.py)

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
endif()

ament_package()

