cmake_minimum_required(VERSION 3.8)

project(qrb_ros_people_reid)

# Compiler settings
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

#
# Dependencies
#
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(qrb_ros_tensor_list_msgs REQUIRED)
find_package(qrb_ros_people_reid_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

#
# People Re-ID Component
#
add_library(people_reid_component SHARED
  src/people_reid_node.cpp
)

target_include_directories(people_reid_component
  PRIVATE
    include
    ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(people_reid_component
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  qrb_ros_tensor_list_msgs
  qrb_ros_people_reid_msgs
  cv_bridge
)

target_link_libraries(people_reid_component
  ${OpenCV_LIBRARIES}
)

#
# Register ROS 2 Component
#
rclcpp_components_register_node(people_reid_component
  PLUGIN "qrb_ros::people_reid::PeopleReIDNode"
  EXECUTABLE people_reid_node_exe
)

#
# Install targets
#
install(
  TARGETS
    people_reid_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#
# Install headers
#
install(
  DIRECTORY include/
  DESTINATION include
)

#
# Install launch files
#
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

#
# Export dependencies
#
ament_export_dependencies(
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  qrb_ros_tensor_list_msgs
  qrb_ros_people_reid_msgs
  cv_bridge
)

ament_package()
