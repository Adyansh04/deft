cmake_minimum_required(VERSION 3.22)
project(piper_robot LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(piper_cmake REQUIRED)
find_package(rclcpp REQUIRED)

add_library(piper_robot src/gripper_model.cpp src/robot_profile.cpp)
piper_target_defaults(piper_robot)
target_include_directories(piper_robot PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(piper_robot PUBLIC rclcpp::rclcpp)

install(TARGETS piper_robot EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
# Loaded by path from Python outside ROS (the simulator, Isaac Lab, GraspGenX, LeRobot).
install(FILES python/robot_profile.py python/robot_contract.py DESTINATION share/${PROJECT_NAME}/python)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gripper_model test/test_gripper_model.cpp)
  piper_target_defaults(test_gripper_model)
  target_link_libraries(test_gripper_model piper_robot)
  ament_add_gtest(test_robot_profile test/test_robot_profile.cpp)
  piper_target_defaults(test_robot_profile)
  target_link_libraries(test_robot_profile piper_robot)
  target_compile_definitions(test_robot_profile PRIVATE
    TEST_ROBOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/test_robot")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot_profile_py test/test_robot_profile_py.py)
  ament_add_pytest_test(test_contract test/test_contract.py)
endif()

ament_package()
