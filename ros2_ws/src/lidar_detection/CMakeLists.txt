cmake_minimum_required(VERSION 3.8)
project(lidar_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(dependencies
  detection_interfaces
  rclcpp
  rclcpp_action
  rclcpp_components
  sensor_msgs
  geometry_msgs
)

# find dependencies
find_package(ament_cmake REQUIRED)
foreach( dep ${dependencies} )
  find_package( ${dep} REQUIRED )
endforeach()

add_library(lidar_detection_action_server SHARED
  src/lidar_detection.cpp)
target_include_directories(lidar_detection_action_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(lidar_detection_action_server
  PRIVATE "LIDAR_DETECTION_BUILDING_DLL")
ament_target_dependencies(lidar_detection_action_server
  "detection_interfaces"
  "rclcpp"
  "rclcpp_action"
  "rclcpp_components"
  "sensor_msgs"
  "geometry_msgs")
rclcpp_components_register_node(lidar_detection_action_server 
  PLUGIN "LidarDetectionActionServer" 
  EXECUTABLE lidar_detection)
install(TARGETS
  lidar_detection_action_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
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
