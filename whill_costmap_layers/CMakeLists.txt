cmake_minimum_required(VERSION 3.8)
project(whill_costmap_layers)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)

add_library(local_costmap_projection_layer SHARED
  src/local_costmap_projection_layer.cpp
)

target_compile_features(local_costmap_projection_layer PUBLIC cxx_std_17)

ament_target_dependencies(local_costmap_projection_layer
  rclcpp
  rclcpp_lifecycle
  nav2_util
  nav2_costmap_2d
  nav2_msgs
  pluginlib
)

pluginlib_export_plugin_description_file(
  nav2_costmap_2d costmap_plugins.xml
)

install(TARGETS local_costmap_projection_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package()