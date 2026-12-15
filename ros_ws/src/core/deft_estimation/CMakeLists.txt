cmake_minimum_required(VERSION 3.22)
project(deft_estimation LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(deft_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(deft_robot REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(deft_estimation src/wrench_estimator.cpp)
deft_target_defaults(deft_estimation)
# Linked into shared libraries: the state estimator's component and the guarded motion controller.
set_target_properties(deft_estimation PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(deft_estimation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(deft_estimation PUBLIC Eigen3::Eigen kdl_parser::kdl_parser orocos-kdl)

add_library(state_estimator_component SHARED src/state_estimator.cpp)
deft_target_defaults(state_estimator_component)
target_link_libraries(state_estimator_component PRIVATE
  deft_estimation
  deft_robot::deft_robot
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
)
rclcpp_components_register_node(state_estimator_component
  PLUGIN "deft_estimation::StateEstimator" EXECUTABLE state_estimator)

# The wrench model is a library of its own: deft_controllers runs it in its control loop.
install(TARGETS deft_estimation EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS state_estimator_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 kdl_parser orocos_kdl_vendor)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wrench_estimator test/test_wrench_estimator.cpp)
  deft_target_defaults(test_wrench_estimator)
  target_link_libraries(test_wrench_estimator deft_estimation)
endif()

ament_package()
