#include "piper_robot/robot_profile.hpp"

#include <algorithm>
#include <format>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/node.hpp>

namespace piper_robot
{
namespace
{

template <typename Item>
const Item & named(const std::vector<Item> & items, const std::string & name, const char * kind)
{
    const auto found = std::ranges::find(items, name, &Item::name);
    if (found == items.end())
    {
        throw std::invalid_argument(std::format("the robot has no {} '{}'", kind, name));
    }
    return *found;
}

double degToRad(double deg)
{
    return deg * std::numbers::pi / 180.0;
}

}  // namespace

const Arm & RobotProfile::arm(const std::string & arm_name) const
{
    if (arm_name.empty())
    {
        if (arms.size() != 1)
        {
            throw std::invalid_argument(
                std::format(
                    "robot '{}' has {} arms: name the one this node drives", name, arms.size()));
        }
        return arms.front();
    }
    return named(arms, arm_name, "arm");
}

const Gripper & RobotProfile::gripper(const std::string & gripper_name) const
{
    return named(grippers, gripper_name, "gripper");
}

const Camera & RobotProfile::camera(const std::string & camera_name) const
{
    if (camera_name.empty())
    {
        if (cameras.size() != 1)
        {
            throw std::invalid_argument(
                std::format(
                    "robot '{}' has {} cameras: name the one this node uses",
                    name,
                    cameras.size()));
        }
        return cameras.front();
    }
    return named(cameras, camera_name, "camera");
}

RobotProfile readProfile(rclcpp::Node & node)
{
    RobotProfile profile;
    profile.name = required<std::string>(node, "robot.name");
    profile.planning_frame = required<std::string>(node, "robot.planning_frame");

    for (const auto & name : required<std::vector<std::string>>(node, "robot.end_effectors"))
    {
        const std::string key = "robot.end_effector." + name + ".";
        const auto kind = required<std::string>(node, key + "kind");
        if (kind != "parallel")
        {
            throw std::invalid_argument(
                std::format("{}kind is '{}': only parallel grippers are supported", key, kind));
        }
        profile.grippers.push_back(
            Gripper{
                .name = name,
                .group = required<std::string>(node, key + "group"),
                .action = required<std::string>(node, key + "action"),
                .joint = required<std::string>(node, key + "joint"),
                .model = GripperModel(
                    required<std::vector<double>>(node, key + "opening.joint"),
                    required<std::vector<double>>(node, key + "opening.width_m")),
                .pads =
                    Pads{
                        .length_m = required<double>(node, key + "pads.length_m"),
                        .width_m = required<double>(node, key + "pads.width_m"),
                        .thickness_m = required<double>(node, key + "pads.thickness_m"),
                    },
                .touch_links = required<std::vector<std::string>>(node, key + "touch_links"),
            });
    }

    for (const auto & name : required<std::vector<std::string>>(node, "robot.arms"))
    {
        const std::string key = "robot.arm." + name + ".";
        Arm arm{
            .name = name,
            .group = required<std::string>(node, key + "group"),
            .base_frame = required<std::string>(node, key + "base_frame"),
            .tcp_frame = required<std::string>(node, key + "tcp_frame"),
            .joints = required<std::vector<std::string>>(node, key + "joints"),
            .end_effector = required<std::string>(node, key + "end_effector"),
            .ready_state = required<std::string>(node, key + "ready_state"),
            .rest_state = required<std::string>(node, key + "rest_state"),
            .wrist_turn_joint = required<std::string>(node, key + "wrist_turn_joint"),
            .trajectory_controller = required<std::string>(node, key + "trajectory_controller"),
        };
        if (std::ranges::find(arm.joints, arm.wrist_turn_joint) == arm.joints.end())
        {
            throw std::invalid_argument(
                std::format(
                    "{}wrist_turn_joint '{}' is not one of the arm's joints",
                    key,
                    arm.wrist_turn_joint));
        }
        static_cast<void>(profile.gripper(arm.end_effector));
        profile.arms.push_back(std::move(arm));
    }
    if (profile.arms.empty())
    {
        throw std::invalid_argument("robot.arms is empty: the robot needs an arm");
    }

    // A robot without cameras leaves robot.cameras out: parameter files hold no empty lists.
    if (!node.has_parameter("robot.cameras"))
    {
        node.declare_parameter("robot.cameras", std::vector<std::string>{});
    }
    for (const auto & name : node.get_parameter("robot.cameras").as_string_array())
    {
        const std::string key = "robot.camera." + name + ".";
        profile.cameras.push_back(
            Camera{
                .name = name,
                .frame = required<std::string>(node, key + "frame"),
                .colour_topic = required<std::string>(node, key + "colour_topic"),
                .depth_topic = required<std::string>(node, key + "depth_topic"),
                .info_topic = required<std::string>(node, key + "info_topic"),
                .hfov_rad = degToRad(required<double>(node, key + "hfov_deg")),
                .vfov_rad = degToRad(required<double>(node, key + "vfov_deg")),
            });
    }
    return profile;
}

DrivenArm readDrivenArm(rclcpp::Node & node)
{
    const RobotProfile profile = readProfile(node);
    const Arm & arm = profile.arm(required<std::string>(node, "arm"));
    return DrivenArm{
        .planning_frame = profile.planning_frame,
        .arm = arm,
        .gripper = profile.gripper(arm.end_effector)};
}

}  // namespace piper_robot
