#pragma once

#include <format>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/exceptions.hpp>
#include <rclcpp/node.hpp>

#include "piper_robot/gripper_model.hpp"

namespace piper_robot
{

/** @brief One arm: its planning group, frames, joints and the named states the stack uses. */
struct Arm
{
    /** @brief The arm's name in the profile, e.g. `main`, `left`. */
    std::string name;
    /** @brief Its MoveIt planning group. */
    std::string group;
    /** @brief The frame its first joint sits in. */
    std::string base_frame;
    /** @brief Its TCP: origin between the pads, +z the approach out of the palm, +y closing. */
    std::string tcp_frame;
    /** @brief Its joints from the base out. */
    std::vector<std::string> joints;
    /** @brief The gripper on it, by its name in the profile. */
    std::string end_effector;
    /** @brief The SRDF state it waits in, and the one it rests in when the stack stops. */
    std::string ready_state;
    std::string rest_state;
    /** @brief The joint that turns the TCP about its approach (screws and twists). */
    std::string wrist_turn_joint;
    /** @brief Its joint trajectory controller. */
    std::string trajectory_controller;
};

/** @brief A finger pad: along the approach, across the fingers, and the finger's thickness. */
struct Pads
{
    double length_m{0.0};
    double width_m{0.0};
    double thickness_m{0.0};
};

/** @brief A parallel gripper and how its controlled joint maps to its opening. */
struct Gripper
{
    /** @brief The gripper's name in the profile. */
    std::string name;
    /** @brief Its MoveIt planning group. */
    std::string group;
    /** @brief Its parallel gripper action, e.g. `/gripper_controller/gripper_cmd`. */
    std::string action;
    /** @brief The joint the action commands. */
    std::string joint;
    /** @brief The opening between the pads as a function of that joint. */
    GripperModel model;
    Pads pads;
    /** @brief Links a held object may touch. */
    std::vector<std::string> touch_links;
};

/** @brief A camera of the robot: its optical frame, topics and fields of view. */
struct Camera
{
    std::string name;
    /** @brief The colour optical frame; depth is registered to colour. */
    std::string frame;
    std::string colour_topic;
    std::string depth_topic;
    std::string info_topic;
    /** @brief Fields of view of the colour image the stack uses, radians. */
    double hfov_rad{0.0};
    double vfov_rad{0.0};
};

/**
 * @brief The robot's shared facts: what more than one node, the simulator or the trainer need.
 * @details Read from a node's `robot.*` parameters, which the robot's `config/robot.yaml` holds.
 * Lists of named items are a list of names plus one parameter group each (`robot.arms` and
 * `robot.arm.<name>.*`), as ROS parameters hold no lists of maps; a robot without cameras leaves
 * `robot.cameras` out, as parameter files hold no empty lists.
 */
struct RobotProfile
{
    std::string name;
    /** @brief MoveIt's planning frame: the root every pose of the stack is given in. */
    std::string planning_frame;
    std::vector<Arm> arms;
    std::vector<Gripper> grippers;
    std::vector<Camera> cameras;

    /**
     * @brief An arm by name.
     * @param[in] arm_name The arm's name; empty for the robot's only arm.
     * @return The arm.
     * @throws std::invalid_argument If there is no such arm, or `arm_name` is empty and the robot
     * has several.
     */
    [[nodiscard]] const Arm & arm(const std::string & arm_name) const;

    /**
     * @brief A gripper by name.
     * @param[in] gripper_name The gripper's name.
     * @return The gripper.
     * @throws std::invalid_argument If there is no such gripper.
     */
    [[nodiscard]] const Gripper & gripper(const std::string & gripper_name) const;

    /**
     * @brief A camera by name.
     * @param[in] camera_name The camera's name; empty for the robot's only camera.
     * @return The camera.
     * @throws std::invalid_argument If there is no such camera, or `camera_name` is empty and the
     * robot has none or several.
     */
    [[nodiscard]] const Camera & camera(const std::string & camera_name) const;
};

/**
 * @brief Declares a parameter without a default and returns the value a file or override gives.
 * @tparam T The parameter's type (`double`, `std::int64_t`, `bool`, `std::string` or a vector).
 * @param[in,out] node The node; the parameter is declared on it unless it already is.
 * @param[in] name The parameter's name.
 * @return Its value.
 * @throws std::invalid_argument If nothing sets it, or it has another type; the message names it.
 */
template <typename T>
[[nodiscard]] T required(rclcpp::Node & node, const std::string & name)
{
    try
    {
        if (!node.has_parameter(name))
        {
            node.declare_parameter<T>(name);
        }
        return node.get_parameter(name).get_value<T>();
    }
    // The declaration refuses a typed parameter nothing sets; the read refuses an unset one.
    catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &)
    {
        throw std::invalid_argument(
            std::format(
                "parameter '{}' is not set: give it in the node's YAML, the robot's profile or "
                "the robot's overlay for this node",
                name));
    }
    catch (const rclcpp::exceptions::ParameterUninitializedException &)
    {
        throw std::invalid_argument(
            std::format(
                "parameter '{}' is not set: give it in the node's YAML, the robot's profile or "
                "the robot's overlay for this node",
                name));
    }
    catch (const rclcpp::exceptions::InvalidParameterTypeException & error)
    {
        throw std::invalid_argument(
            std::format("parameter '{}' has the wrong type: {}", name, error.what()));
    }
}

/** @brief The arm a node drives, its gripper and the planning frame, copied out of the profile. */
struct DrivenArm
{
    std::string planning_frame;
    Arm arm;
    Gripper gripper;
};

/**
 * @brief Reads and checks the robot's profile from a node's `robot.*` parameters.
 * @param[in,out] node The node; the profile's parameters are declared on it.
 * @return The profile.
 * @throws std::invalid_argument If a value is missing or of the wrong type, a gripper is not a
 * parallel one, its opening table is invalid, or an arm names a gripper the profile lacks.
 */
[[nodiscard]] RobotProfile readProfile(rclcpp::Node & node);

/**
 * @brief Reads the profile and picks the arm a node drives by its `arm` parameter.
 * @param[in,out] node The node; the profile's parameters and `arm` are declared on it.
 * @return The planning frame, the arm (`arm` empty: the robot's only arm) and its gripper.
 * @throws std::invalid_argument As readProfile, or if `arm` is unset or names no arm.
 */
[[nodiscard]] DrivenArm readDrivenArm(rclcpp::Node & node);

}  // namespace piper_robot
