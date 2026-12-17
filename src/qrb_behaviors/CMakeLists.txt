cmake_minimum_required(VERSION 3.22)

project(qrb_behaviors)

find_package(moveit_pro_package REQUIRED)
find_package(qrb_ros_people_reid_msgs  REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

moveit_pro_package()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  moveit_pro_behavior
  moveit_pro_behavior_interface
  pluginlib
  rclcpp
  sensor_msgs
  vision_msgs
  qrb_ros_people_reid_msgs
)

foreach(package IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${package} REQUIRED)
endforeach()

# Build a single shared library containing all QRB behaviors
add_library(
  qrb_behaviors
  SHARED
  src/get_detections_2d_from_qrb_yolo.cpp
  src/get_target_peopson_from_qrb_reid.cpp
  src/register_behaviors.cpp
)

target_include_directories(
  qrb_behaviors
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  qrb_behaviors
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

install(
  TARGETS qrb_behaviors
  EXPORT qrb_behaviorsTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

pluginlib_export_plugin_description_file(
  moveit_pro_behavior_interface
  qrb_behaviors_plugin_description.xml
)

ament_export_targets(
  qrb_behaviorsTargets
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()
