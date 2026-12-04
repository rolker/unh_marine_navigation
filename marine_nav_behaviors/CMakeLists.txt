cmake_minimum_required(VERSION 3.14.4)

project(marine_nav_behaviors)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(marine_nav_interfaces REQUIRED)
find_package(marine_nav_utilities REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(marine_nav_hover_behavior SHARED
  src/hover.cpp
)

target_include_directories(marine_nav_hover_behavior
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")


target_compile_definitions(marine_nav_hover_behavior PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# nav2_behaviors exports no CMake target on Nav2 Jazzy (include dirs and
# libraries only) and its targets after Jazzy, so both the targets and the
# classic variables are used, as ament_target_dependencies did. Hover calls
# nav2_util::getCurrentPose and includes nav2_compat.hpp, which needs
# nav2_util on Jazzy, so nav2_util is linked directly.
target_include_directories(marine_nav_hover_behavior PUBLIC ${nav2_behaviors_INCLUDE_DIRS})

target_link_libraries(marine_nav_hover_behavior
  ${nav2_behaviors_TARGETS}
  ${nav2_behaviors_LIBRARIES}
  ${nav2_util_TARGETS}
  ${pluginlib_TARGETS}
  ${marine_nav_interfaces_TARGETS}
  ${marine_nav_utilities_TARGETS}
  ${rclcpp_TARGETS}
  ${rclcpp_lifecycle_TARGETS}
  ${visualization_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${tf2_ros_TARGETS}
)

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)

install(TARGETS marine_nav_hover_behavior
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES behavior_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hover_heading
    test/test_hover_heading.cpp
  )
  if(TARGET test_hover_heading)
    target_include_directories(test_hover_heading PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    )
  endif()

  ament_add_gtest(test_hover_speed
    test/test_hover_speed.cpp
  )
  if(TARGET test_hover_speed)
    target_include_directories(test_hover_speed PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    )
  endif()

  ament_add_gtest(test_hover_visualization
    test/test_hover_visualization.cpp
  )
  if(TARGET test_hover_visualization)
    target_include_directories(test_hover_visualization PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    )
    target_link_libraries(test_hover_visualization
      marine_nav_hover_behavior
    )
    target_link_libraries(test_hover_visualization
      ${rclcpp_TARGETS}
      ${rclcpp_lifecycle_TARGETS}
      ${nav2_behaviors_TARGETS}
      ${nav2_behaviors_LIBRARIES}
    )
  endif()
endif()

ament_package()
