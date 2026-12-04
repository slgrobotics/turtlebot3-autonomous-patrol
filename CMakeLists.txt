cmake_minimum_required(VERSION 3.15)
project(turtlebot3_autonomous_patrol)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GeographicLib REQUIRED IMPORTED_TARGET geographiclib)
# robot_localization exports Boost, which provides its own CMake config.
cmake_policy(PUSH)
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()
find_package(robot_localization REQUIRED)
cmake_policy(POP)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RestartPatrol.action"
  "action/MockArmOperation.action"
  "action/PatrolCommand.action"
  "srv/ListPatrolTools.srv"
  "srv/ListPatrolStops.srv"
  "msg/PatrolStatus.msg"
  "msg/PatrolPauseContext.msg"
  "msg/PatrolCommandResult.msg"
  DEPENDENCIES builtin_interfaces
)
rosidl_get_typesupport_target(patrol_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

# --- Library ---
add_library(patrol_bt_nodes SHARED
  src/register_nodes.cpp
)
target_link_libraries(patrol_bt_nodes PRIVATE
  behaviortree_cpp::behaviortree_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  std_msgs::std_msgs__rosidl_typesupport_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  robot_localization::robot_localization__rosidl_typesupport_cpp
  PkgConfig::GeographicLib
  tf2::tf2
  tf2_ros::tf2_ros
  ament_index_cpp::ament_index_cpp
  nlohmann_json::nlohmann_json
  yaml-cpp::yaml-cpp
  "${patrol_typesupport}"
)
target_include_directories(patrol_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# --- Executable ---
add_executable(patrol_commander src/patrol_commander.cpp)
target_link_libraries(patrol_commander PRIVATE
  behaviortree_cpp::behaviortree_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  std_msgs::std_msgs__rosidl_typesupport_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  robot_localization::robot_localization__rosidl_typesupport_cpp
  PkgConfig::GeographicLib
  visualization_msgs::visualization_msgs__rosidl_typesupport_cpp
  tf2::tf2
  tf2_ros::tf2_ros
  ament_index_cpp::ament_index_cpp
  nlohmann_json::nlohmann_json
  yaml-cpp::yaml-cpp
  "${patrol_typesupport}"
)
target_include_directories(patrol_commander PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# --- Install ---
install(DIRECTORY worlds models launch config maps
  DESTINATION share/${PROJECT_NAME}/
)
install(TARGETS patrol_bt_nodes patrol_commander
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/patrol_mock_arm.py scripts/patrol_mcp_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
