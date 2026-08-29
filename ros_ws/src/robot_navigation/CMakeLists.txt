cmake_minimum_required(VERSION 3.20)
project(robot_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# The installed DWB runtime is complete, but this machine does not have the
# nav2_common CMake development package pulled in by dwb_coreConfig.cmake.
# Locate the already-installed DWB headers and library from the ROS prefix
# without importing that unnecessary transitive CMake dependency.
get_filename_component(ROS_INSTALL_PREFIX "${dwb_msgs_DIR}/../../.." ABSOLUTE)
file(GLOB ROS_INCLUDE_CANDIDATES LIST_DIRECTORIES true
  "${ROS_INSTALL_PREFIX}/include/*"
)
foreach(ROS_INCLUDE_CANDIDATE IN LISTS ROS_INCLUDE_CANDIDATES)
  if(IS_DIRECTORY "${ROS_INCLUDE_CANDIDATE}")
    list(APPEND ROS_INCLUDE_DIRS "${ROS_INCLUDE_CANDIDATE}")
  endif()
endforeach()

find_library(DWB_CORE_LIBRARY
  NAMES dwb_core
  PATHS "${ROS_INSTALL_PREFIX}/lib"
  REQUIRED
  NO_DEFAULT_PATH
)

find_library(NAV2_COSTMAP_CORE_LIBRARY
  NAMES nav2_costmap_2d_core
  PATHS "${ROS_INSTALL_PREFIX}/lib"
  REQUIRED
  NO_DEFAULT_PATH
)

add_library(robot_navigation_critics SHARED
  src/orthogonal_motion_critic.cpp
)

add_library(robot_navigation_planners SHARED
  src/four_neighbor_astar_planner.cpp
)

add_library(robot_navigation_controllers SHARED
  src/orthogonal_segment_controller.cpp
)

target_include_directories(robot_navigation_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE ${ROS_INCLUDE_DIRS}
)

target_link_libraries(robot_navigation_controllers
  geometry_msgs::geometry_msgs
  nav_msgs::nav_msgs
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  "${NAV2_COSTMAP_CORE_LIBRARY}"
)

target_include_directories(robot_navigation_planners PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE ${ROS_INCLUDE_DIRS}
)

target_link_libraries(robot_navigation_planners
  geometry_msgs::geometry_msgs
  nav_msgs::nav_msgs
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  "${NAV2_COSTMAP_CORE_LIBRARY}"
)

target_include_directories(robot_navigation_critics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE ${ROS_INCLUDE_DIRS}
)

target_link_libraries(robot_navigation_critics
  dwb_msgs::dwb_msgs
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  "${DWB_CORE_LIBRARY}"
)

pluginlib_export_plugin_description_file(
  dwb_core
  robot_navigation_critics.xml
)

pluginlib_export_plugin_description_file(
  nav2_core
  robot_navigation_planners.xml
)

pluginlib_export_plugin_description_file(
  nav2_core
  robot_navigation_controllers.xml
)

install(DIRECTORY
        config
        launch
        maps
        rviz
        behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  robot_navigation_critics
  robot_navigation_planners
  robot_navigation_controllers
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(
  robot_navigation_critics
  robot_navigation_planners
  robot_navigation_controllers
)
ament_export_dependencies(
  dwb_msgs
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
if(BUILD_TESTING)
  add_executable(orthogonal_motion_critic_test
    test/orthogonal_motion_critic_test.cpp
  )
  target_include_directories(orthogonal_motion_critic_test PRIVATE
    ${ROS_INCLUDE_DIRS}
  )
  target_link_libraries(orthogonal_motion_critic_test
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    "${DWB_CORE_LIBRARY}"
  )
  add_test(
    NAME orthogonal_motion_critic_test
    COMMAND orthogonal_motion_critic_test
  )

  add_executable(four_neighbor_astar_planner_test
    test/four_neighbor_astar_planner_test.cpp
  )
  target_include_directories(four_neighbor_astar_planner_test PRIVATE
    ${ROS_INCLUDE_DIRS}
  )
  target_link_libraries(four_neighbor_astar_planner_test
    robot_navigation_planners
  )
  add_test(
    NAME four_neighbor_astar_planner_test
    COMMAND four_neighbor_astar_planner_test
  )

  add_executable(four_neighbor_planner_plugin_test
    test/four_neighbor_planner_plugin_test.cpp
  )
  target_include_directories(four_neighbor_planner_plugin_test PRIVATE
    ${ROS_INCLUDE_DIRS}
  )
  target_link_libraries(four_neighbor_planner_plugin_test
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    "${NAV2_COSTMAP_CORE_LIBRARY}"
  )
  add_test(
    NAME four_neighbor_planner_plugin_test
    COMMAND four_neighbor_planner_plugin_test
  )

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
