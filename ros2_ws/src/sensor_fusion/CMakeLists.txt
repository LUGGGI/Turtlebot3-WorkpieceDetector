cmake_minimum_required(VERSION 3.8)
project(sensor_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# set build options toggle with:
# --cmake-args -DBUILD_NON_PLUGIN=ON
option(BUILD_NON_PLUGIN "Build the non-plugin version" ON)
# --cmake-args -DBUILD_PLUGIN=OFF
option(BUILD_PLUGIN "Build the plugin version" ON)

set(dependencies
  rclcpp
  behaviortree_cpp
  behaviortree_ros2
  detection_interfaces
  geometry_msgs
)
# find dependencies
find_package(ament_cmake REQUIRED)
foreach( dep ${dependencies} )
  find_package( ${dep} REQUIRED )
endforeach()

# make plugin version
if(BUILD_PLUGIN)
  # create the plugins
  add_library(sensor_fusion_plugin SHARED src/sensor_fusion.cpp )
  target_compile_definitions(sensor_fusion_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(sensor_fusion_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(sensor_fusion_plugin ${dependencies})

  add_library(bt_get_detection_boxes_srv_client_plugin SHARED src/bt_get_detection_boxes_srv_client.cpp )
  target_compile_definitions(bt_get_detection_boxes_srv_client_plugin PRIVATE  BT_PLUGIN_EXPORT )
  target_compile_features(bt_get_detection_boxes_srv_client_plugin PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(
    bt_get_detection_boxes_srv_client_plugin 
    "detection_interfaces"
    "behaviortree_ros2"
  )

  # install plugin for other packages to load
  install(TARGETS
    sensor_fusion_plugin
    bt_get_detection_boxes_srv_client_plugin
    LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
    ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
    RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
  )
endif()

# make non-plugin version
if(BUILD_NON_PLUGIN)
  add_executable(sensor_fusion src/sensor_fusion.cpp src/bt_get_detection_boxes_srv_client.cpp)
  target_include_directories(sensor_fusion PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_features(sensor_fusion PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  ament_target_dependencies(sensor_fusion ${dependencies})

  install(TARGETS sensor_fusion
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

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
