#include <gmock/gmock.h>

#include <memory>

#include <controller_manager/controller_manager.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros2_control_test_assets/descriptions.hpp>

// The controller manager finds the plugin by its type and loads it.
TEST(GuardedMotionController, LoadsAsAPlugin)
{
    rclcpp::init(0, nullptr);
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    controller_manager::ControllerManager manager(
        executor, ros2_control_test_assets::minimal_robot_urdf, true, "test_controller_manager");
    manager.set_parameter(
        {"guarded_motion_controller.type", "deft_controllers/GuardedMotionController"});
    EXPECT_NE(manager.load_controller("guarded_motion_controller"), nullptr);
    rclcpp::shutdown();
}
