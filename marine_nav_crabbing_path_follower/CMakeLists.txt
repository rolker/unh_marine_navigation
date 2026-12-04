cmake_minimum_required(VERSION 3.14.4)

project(marine_nav_crabbing_path_follower)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_toolbox REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(marine_control REQUIRED)
find_package(marine_nav_utilities REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/crabbing_path_follower.cpp
  src/end_gate_goal_checker.cpp
  src/stall_monitor.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# nav2_core exports no CMake target on Nav2 Jazzy (header-only, include dirs
# and its dependencies' libraries only) and only its target after Jazzy, so
# both the target and the classic variables are used, as
# ament_target_dependencies did.
target_include_directories(${PROJECT_NAME} PUBLIC ${nav2_core_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME}
  ${control_toolbox_TARGETS}
  ${geometry_msgs_TARGETS}
  ${marine_control_TARGETS}
  ${marine_nav_utilities_TARGETS}
  ${nav2_core_TARGETS}
  ${nav2_core_LIBRARIES}
  ${nav2_costmap_2d_TARGETS}
  ${nav2_util_TARGETS}
  ${pluginlib_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  ${tf2_TARGETS}
  ${visualization_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(nav2_core plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin/${PROJECT_NAME}
)

install(FILES plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_geometry test/test_path_geometry.cpp)
  if(TARGET test_path_geometry)
    target_include_directories(test_path_geometry PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_path_geometry ${geometry_msgs_TARGETS})
  endif()

  ament_add_gtest(test_cursor_scan test/test_cursor_scan.cpp)
  if(TARGET test_cursor_scan)
    target_include_directories(test_cursor_scan PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_cursor_scan ${geometry_msgs_TARGETS})
    # libstdc++ bounds checks: an out-of-range poses[] read aborts the test.
    target_compile_definitions(test_cursor_scan PRIVATE _GLIBCXX_ASSERTIONS)
  endif()

  ament_add_gtest(test_plan_cursor test/test_plan_cursor.cpp)
  if(TARGET test_plan_cursor)
    target_include_directories(test_plan_cursor PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_plan_cursor ${geometry_msgs_TARGETS})
  endif()

  ament_add_gtest(test_gain_schedule test/test_gain_schedule.cpp)
  if(TARGET test_gain_schedule)
    target_include_directories(test_gain_schedule PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_gain_schedule ${geometry_msgs_TARGETS})
  endif()

  ament_add_gtest(test_turn_speed_factor test/test_turn_speed_factor.cpp)
  if(TARGET test_turn_speed_factor)
    target_include_directories(test_turn_speed_factor PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_turn_speed_factor ${geometry_msgs_TARGETS})
  endif()

  # StallMonitor is ROS-free: compile it straight into its test.
  ament_add_gtest(test_stall_monitor test/test_stall_monitor.cpp src/stall_monitor.cpp)
  if(TARGET test_stall_monitor)
    target_include_directories(test_stall_monitor PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
  endif()

  # End-gate goal checker: the pure gate geometry (end_gate.hpp) plus the
  # plugin class's parameters, against a bare LifecycleNode.
  ament_add_gtest(test_end_gate test/test_end_gate.cpp)
  if(TARGET test_end_gate)
    target_link_libraries(test_end_gate ${PROJECT_NAME})
    target_link_libraries(test_end_gate ${rclcpp_TARGETS} ${rclcpp_lifecycle_TARGETS})
  endif()

  ament_add_gtest(test_curvature_speed_factor test/test_curvature_speed_factor.cpp)
  if(TARGET test_curvature_speed_factor)
    target_include_directories(test_curvature_speed_factor PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
    target_link_libraries(test_curvature_speed_factor ${geometry_msgs_TARGETS})
  endif()

  # marine_control device-control wiring (unh_marine_autonomy#140 / ADR-0003 —
  # the external marine_control device-control ADR, not this workspace's ADR-0003):
  # exercises the real declareCrabbingDefaultSpeed / declareCrabbingControlParams /
  # bindCrabbingControls helpers against a LifecycleNode + ControlServer (no nav2
  # bring-up). Verifies the fifteen controls are advertised with their ranges/groups, a
  # platform _range override is honoured, an in-range change applies, and an
  # out-of-range change is rejected by the FloatingPointRange over the channel.
  ament_add_gtest(test_crabbing_control test/test_crabbing_control.cpp)
  target_link_libraries(test_crabbing_control ${PROJECT_NAME})
  target_include_directories(test_crabbing_control PRIVATE ${nav2_core_INCLUDE_DIRS})
  find_package(tf2_ros REQUIRED)
  target_link_libraries(test_crabbing_control
    ${marine_control_TARGETS}
    ${marine_control_interfaces_TARGETS}
    ${nav2_core_TARGETS}
    ${nav2_core_LIBRARIES}
    ${nav2_costmap_2d_TARGETS}
    ${rclcpp_TARGETS}
    ${rclcpp_lifecycle_TARGETS}
    ${tf2_ros_TARGETS}
  )

  # Past the end of the path: the pure steering law, and the real follower on a
  # bare LifecycleNode, one cycle at a time and closed around a kinematic boat
  # (10 m/s demo and 2 m/s echoboat profiles, convergence and an orbit that
  # stall rule 1 must end).
  ament_add_gtest(test_past_end test/test_past_end.cpp)
  if(TARGET test_past_end)
    target_link_libraries(test_past_end ${PROJECT_NAME})
    target_include_directories(test_past_end PRIVATE ${nav2_core_INCLUDE_DIRS})
    target_link_libraries(test_past_end
      ${geometry_msgs_TARGETS}
      ${nav2_core_TARGETS}
      ${nav2_core_LIBRARIES}
      ${nav2_costmap_2d_TARGETS}
      ${rclcpp_TARGETS}
      ${rclcpp_lifecycle_TARGETS}
      ${tf2_TARGETS}
      ${tf2_ros_TARGETS}
    )
  endif()
endif()

ament_package()
