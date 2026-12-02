#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "piper_robot/robot_profile.hpp"

namespace piper_robot
{
namespace
{

using Overrides = std::vector<rclcpp::Parameter>;

Overrides oneArm()
{
    using S = std::vector<std::string>;
    using D = std::vector<double>;
    return {
        {"robot.name", "test_arm"},
        {"robot.planning_frame", "world"},
        {"robot.end_effectors", S{"gripper"}},
        {"robot.end_effector.gripper.kind", "parallel"},
        {"robot.end_effector.gripper.group", "hand"},
        {"robot.end_effector.gripper.action", "/hand_controller/gripper_cmd"},
        {"robot.end_effector.gripper.joint", "finger"},
        {"robot.end_effector.gripper.opening.joint", D{0.0, 0.8}},
        {"robot.end_effector.gripper.opening.width_m", D{0.085, 0.0}},
        {"robot.end_effector.gripper.pads.length_m", 0.03},
        {"robot.end_effector.gripper.pads.width_m", 0.02},
        {"robot.end_effector.gripper.pads.thickness_m", 0.01},
        {"robot.end_effector.gripper.touch_links", S{"palm", "finger_left", "finger_right"}},
        {"robot.arms", S{"main"}},
        {"robot.arm.main.group", "manipulator"},
        {"robot.arm.main.base_frame", "base"},
        {"robot.arm.main.tcp_frame", "tool"},
        {"robot.arm.main.joints", S{"a1", "a2", "a3", "a4", "a5", "a6", "a7"}},
        {"robot.arm.main.end_effector", "gripper"},
        {"robot.arm.main.ready_state", "home"},
        {"robot.arm.main.rest_state", "folded"},
        {"robot.arm.main.wrist_turn_joint", "a7"},
        {"robot.arm.main.trajectory_controller", "manipulator_controller"},
        {"robot.cameras", S{"wrist"}},
        {"robot.camera.wrist.frame", "wrist_optical"},
        {"robot.camera.wrist.colour_topic", "/wrist/color"},
        {"robot.camera.wrist.depth_topic", "/wrist/depth"},
        {"robot.camera.wrist.info_topic", "/wrist/info"},
        {"robot.camera.wrist.hfov_deg", 90.0},
        {"robot.camera.wrist.vfov_deg", 60.0},
    };
}

class RobotProfileTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }

    static std::shared_ptr<rclcpp::Node> node(const Overrides & overrides)
    {
        return std::make_shared<rclcpp::Node>(
            "profile_test", rclcpp::NodeOptions().parameter_overrides(overrides));
    }

    static Overrides without(const std::string & name)
    {
        Overrides out;
        for (const auto & p : oneArm())
        {
            if (p.get_name() != name)
            {
                out.push_back(p);
            }
        }
        return out;
    }

    static Overrides with(const std::string & name, const rclcpp::ParameterValue & value)
    {
        Overrides out = without(name);
        out.emplace_back(name, value);
        return out;
    }
};

TEST_F(RobotProfileTest, ReadsAnArmItsGripperAndItsCamera)
{
    const auto n = node(oneArm());
    const RobotProfile profile = readProfile(*n);
    EXPECT_EQ(profile.name, "test_arm");
    const Arm & arm = profile.arm("");
    EXPECT_EQ(arm.group, "manipulator");
    EXPECT_EQ(arm.joints.size(), 7U);
    EXPECT_EQ(&profile.arm("main"), &arm);
    const Gripper & gripper = profile.gripper(arm.end_effector);
    EXPECT_DOUBLE_EQ(gripper.model.maxOpening(), 0.085);
    EXPECT_DOUBLE_EQ(gripper.model.closedJoint(), 0.8);
    EXPECT_DOUBLE_EQ(gripper.pads.thickness_m, 0.01);
    EXPECT_NEAR(profile.camera("").hfov_rad, std::numbers::pi / 2.0, 1e-12);
}

TEST_F(RobotProfileTest, DrivenArmFollowsTheArmParameter)
{
    Overrides overrides = oneArm();
    overrides.emplace_back("arm", "");
    const DrivenArm driven = readDrivenArm(*node(overrides));
    EXPECT_EQ(driven.arm.name, "main");
    EXPECT_EQ(driven.gripper.joint, "finger");
    overrides.back() = rclcpp::Parameter("arm", "left");
    EXPECT_THROW(static_cast<void>(readDrivenArm(*node(overrides))), std::invalid_argument);
}

// The test robot's own profile file (test/test_robot): seven joints, a gripper that closes as its
// joint grows, loaded as the launch files load a profile.
TEST_F(RobotProfileTest, ReadsTheTestRobotsProfileFile)
{
    const auto n = std::make_shared<rclcpp::Node>(
        "test_robot",
        rclcpp::NodeOptions().arguments(
            {"--ros-args", "--params-file", std::string(TEST_ROBOT_DIR) + "/robot.yaml"}));
    const RobotProfile profile = readProfile(*n);
    const Arm & arm = profile.arm("");
    EXPECT_EQ(arm.joints.size(), 7U);
    EXPECT_EQ(arm.wrist_turn_joint, "a7");
    const GripperModel & model = profile.gripper(arm.end_effector).model;
    EXPECT_DOUBLE_EQ(model.openJoint(), 0.0);
    EXPECT_DOUBLE_EQ(model.closedJoint(), 0.8);
    EXPECT_NEAR(model.opening(0.2), 0.0675, 1e-12);  // m, on the table's first segment
}

TEST_F(RobotProfileTest, NamesAMissingKey)
{
    const auto n = node(without("robot.arm.main.tcp_frame"));
    try
    {
        static_cast<void>(readProfile(*n));
        FAIL() << "a missing key was accepted";
    }
    catch (const std::invalid_argument & error)
    {
        EXPECT_NE(std::string(error.what()).find("robot.arm.main.tcp_frame"), std::string::npos);
    }
}

TEST_F(RobotProfileTest, RefusesAWrongType)
{
    const auto n =
        node(with("robot.end_effector.gripper.pads.length_m", rclcpp::ParameterValue("x")));
    EXPECT_THROW(static_cast<void>(readProfile(*n)), std::invalid_argument);
}

TEST_F(RobotProfileTest, RefusesAnUnknownGripperAndWristJoint)
{
    EXPECT_THROW(
        static_cast<void>(readProfile(
            *node(with("robot.arm.main.end_effector", rclcpp::ParameterValue("claw"))))),
        std::invalid_argument);
    EXPECT_THROW(
        static_cast<void>(readProfile(
            *node(with("robot.arm.main.wrist_turn_joint", rclcpp::ParameterValue("a9"))))),
        std::invalid_argument);
    EXPECT_THROW(
        static_cast<void>(readProfile(
            *node(with("robot.end_effector.gripper.kind", rclcpp::ParameterValue("suction"))))),
        std::invalid_argument);
}

TEST_F(RobotProfileTest, CamerasMayBeLeftOut)
{
    Overrides overrides;
    for (const auto & p : oneArm())
    {
        if (!p.get_name().starts_with("robot.camera"))
        {
            overrides.push_back(p);
        }
    }
    const RobotProfile profile = readProfile(*node(overrides));
    EXPECT_TRUE(profile.cameras.empty());
    EXPECT_THROW(static_cast<void>(profile.camera("")), std::invalid_argument);
}

TEST_F(RobotProfileTest, AsksWhichArmWhenThereAreTwo)
{
    Overrides overrides =
        with("robot.arms", rclcpp::ParameterValue(std::vector<std::string>{"left", "right"}));
    for (const std::string side : {"left", "right"})
    {
        for (const auto & p : oneArm())
        {
            const std::string prefix = "robot.arm.main.";
            if (p.get_name().starts_with(prefix))
            {
                overrides.emplace_back(
                    "robot.arm." + side + "." + p.get_name().substr(prefix.size()),
                    p.get_parameter_value());
            }
        }
    }
    const RobotProfile profile = readProfile(*node(overrides));
    EXPECT_EQ(profile.arms.size(), 2U);
    EXPECT_THROW(static_cast<void>(profile.arm("")), std::invalid_argument);
    EXPECT_EQ(profile.arm("right").name, "right");
}

}  // namespace
}  // namespace piper_robot
