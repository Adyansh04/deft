cmake_minimum_required(VERSION 3.22)
project(deft_controllers LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(deft_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(deft_estimation REQUIRED)
find_package(deft_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(onnxruntime_vendor REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(ruckig REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(urdf REQUIRED)

# The motion law and the ONNX policy, without ROS: the node and the tests share them.
add_library(deft_policy SHARED
  src/joint_ramp.cpp
  src/policy.cpp
)
deft_target_defaults(deft_policy)
target_include_directories(deft_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(deft_policy PRIVATE onnxruntime::onnxruntime)

# The guarded moves' logic without ROS, run by the guarded motion controller in its loop.
add_library(deft_guarded_motion src/guarded_motion.cpp)
deft_target_defaults(deft_guarded_motion)
target_include_directories(deft_guarded_motion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
# Linked into the controller's plugin, a shared library.
set_target_properties(deft_guarded_motion PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(deft_guarded_motion PUBLIC
  deft_estimation::deft_estimation
  Eigen3::Eigen
  kdl_parser::kdl_parser
  orocos-kdl
  ruckig::ruckig
  urdf::urdf
)

add_library(deft_guarded_motion_controller SHARED src/guarded_motion_controller.cpp)
deft_target_defaults(deft_guarded_motion_controller)
target_link_libraries(deft_guarded_motion_controller PRIVATE
  deft_guarded_motion
  controller_interface::controller_interface
  ${deft_msgs_TARGETS}
  hardware_interface::hardware_interface
  ${lifecycle_msgs_TARGETS}
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
)
pluginlib_export_plugin_description_file(controller_interface deft_controllers_plugins.xml)

add_executable(policy_runner src/policy_runner.cpp)
deft_target_defaults(policy_runner)
target_link_libraries(policy_runner PRIVATE
  deft_policy
  ${control_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${moveit_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  urdf::urdf
)

install(TARGETS deft_policy deft_guarded_motion deft_guarded_motion_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS policy_runner RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_ramp test/test_joint_ramp.cpp)
  deft_target_defaults(test_joint_ramp)
  target_link_libraries(test_joint_ramp deft_policy)
  ament_add_gtest(test_guarded_motion test/test_guarded_motion.cpp)
  deft_target_defaults(test_guarded_motion)
  target_link_libraries(test_guarded_motion deft_guarded_motion)

  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  ament_add_gmock(test_load_guarded_motion_controller test/test_load_guarded_motion_controller.cpp)
  deft_target_defaults(test_load_guarded_motion_controller)
  target_link_libraries(test_load_guarded_motion_controller
    controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets
  )
endif()

ament_package()
