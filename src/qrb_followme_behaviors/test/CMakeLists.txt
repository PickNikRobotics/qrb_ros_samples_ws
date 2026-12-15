ament_add_gtest(test_behavior_plugins test_behavior_plugins.cpp)
if(TARGET test_behavior_plugins)
  target_compile_features(test_behavior_plugins PUBLIC cxx_std_17)
  target_link_libraries(test_behavior_plugins qrb_followme_behaviors)
  ament_target_dependencies(test_behavior_plugins
    moveit_pro_behavior_interface pluginlib)
endif()

ament_add_gtest(test_arm_runtime_guard test_arm_runtime_guard.cpp)
if(TARGET test_arm_runtime_guard)
  target_compile_features(test_arm_runtime_guard PUBLIC cxx_std_17)
  target_include_directories(test_arm_runtime_guard PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src)
  ament_target_dependencies(test_arm_runtime_guard rclcpp)
endif()
