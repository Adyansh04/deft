#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <expected>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <Eigen/Geometry>
#include <control_msgs/action/parallel_gripper_command.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <deft_msgs/action/guarded_move.hpp>
#include <deft_msgs/action/screw_move.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/srv/get_motion_plan.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "deft_skills/srdf_states.hpp"

namespace deft_skills
{

/**
 * @brief How the arm and the gripper are moved.
 */
struct MotionSettings
{
    /**
     * @brief MoveIt's planning group, the link whose pose the skills set and the planning frame,
     * from the robot's profile.
     */
    std::string group;
    std::string tcp_link;
    std::string planning_frame;

    /**
     * @brief Default speed and acceleration scaling of the arm's moves, 0 to 1.
     */
    double velocity_scale{0.3};
    double acceleration_scale{0.3};

    /**
     * @brief Planning time per pipeline, seconds, and planning attempts.
     */
    double planning_time_s{5.0};
    int attempts{3};

    /**
     * @brief The gripper controller's action, and the joint it commands and reports, from the
     * robot's profile.
     */
    std::string gripper_action;
    std::string gripper_joint;

    /**
     * @brief Longest waits: for a gripper move, an IK answer, a service to appear.
     */
    std::chrono::milliseconds gripper_timeout{15000};
    std::chrono::milliseconds ik_timeout{1000};
    std::chrono::milliseconds service_wait{3000};

    /**
     * @brief Guarded moves: the guarded motion controller (deft_controllers) and the frame its
     * lines are in, the trajectory controller MoveIt moves the arm with, and the controller
     * manager that switches between them. No guarded controller: the robot has none.
     */
    std::string guarded_controller;
    std::string guarded_base_frame;
    std::string trajectory_controller;
    std::string controller_manager{"/controller_manager"};
};

/** @brief How a guarded move ended. */
struct GuardedMove
{
    /// Whether the force stopped it, rather than its distance.
    bool stopped{false};
    /// How far the TCP moved along the direction until it came to rest, metres.
    double travelled_m{0.0};
    /// The force the TCP exerted when it stopped, in the planning frame, N.
    Eigen::Vector3d force_n{Eigen::Vector3d::Zero()};
};

/** @brief How a screw ended. */
struct Screwed
{
    /// Whether the part seated; false when the thread did not take it.
    bool seated{false};
    /// The net turn the way that advances the part, rad, and its advance along the axis, m.
    double turned_rad{0.0};
    double advanced_m{0.0};
    /// Why it did not seat.
    std::string why;
};

/**
 * @class ArmMotion
 * @brief Moves the arm through MoveIt and the gripper through its controller.
 * @details Joint goals are planned with Pilz PTP and, when that fails, OMPL; straight moves of the
 * TCP with Pilz LIN. IK goes through move_group's collision-aware `compute_ik`. Guarded moves go
 * through the guarded motion controller, which takes the arm over from the trajectory controller
 * while they run and hands it back before the next MoveIt move. Every call blocks until done and
 * must come from a thread that no executor of the node runs on.
 *
 * @note One thread moves at a time; stop() may come from any thread.
 */
class ArmMotion
{
public:
    /**
     * @brief Connects to MoveIt and the gripper.
     *
     * @param[in] node The node, owned by a shared pointer and spun by an executor elsewhere.
     * @param[in] settings Group, frames, scalings and timeouts.
     */
    ArmMotion(const rclcpp::Node::SharedPtr & node, MotionSettings settings);

    /**
     * @brief Moves the arm to joint positions.
     *
     * @param[in] targets Positions of the group's joints.
     * @param[in] velocity_scale Speed scaling, 0 to 1; 0 uses the default.
     *
     * @return Nothing, or why the move failed (planning, execution or a stop).
     */
    [[nodiscard]] std::expected<void, std::string> toJoints(
        const JointValues & targets, double velocity_scale = 0.0);

    /**
     * @brief Moves the TCP along a straight line to a pose.
     *
     * @param[in] tcp The TCP's pose in the planning frame.
     * @param[in] velocity_scale Speed scaling, 0 to 1; 0 uses the default.
     *
     * @return Nothing, or why the move failed.
     */
    [[nodiscard]] std::expected<void, std::string> linear(
        const Eigen::Isometry3d & tcp, double velocity_scale = 0.0);

    /**
     * @brief Moves the TCP straight along a direction until it presses along its motion with more
     * than a force, or covers the distance; it then holds there.
     * @details The guarded motion controller runs the move and stops it on the control cycle the
     * force passes the threshold. It stays in charge of the arm until the next MoveIt move, so a
     * later guarded move can keep this one's tare: its threshold then bounds the whole force,
     * not the force added since it started.
     *
     * @param[in] direction In the planning frame; any length.
     * @param[in] distance_m The longest travel, metres.
     * @param[in] speed_m_s Speed, m/s; 0 uses the controller's default.
     * @param[in] force_n The force along the motion that stops it, N.
     * @param[in] keep_tare Keep the previous guarded move's force bias instead of taking one at
     * rest first; refused unless the guarded controller ran that move and stayed in charge.
     * @param[in] compliant Give way across the direction to forces that arise during the move, as
     * the controller's screws do, instead of keeping to the line.
     *
     * @return How it ended, or why it failed (no guarded controller, a refused switch or goal, a
     * fault, a stop).
     */
    [[nodiscard]] std::expected<GuardedMove, std::string> guarded(
        const Eigen::Vector3d & direction,
        double distance_m,
        double speed_m_s,
        double force_n,
        bool keep_tare = false,
        bool compliant = false);

    /**
     * @brief Screws the held part along a thread, or twists it home, with the arm compliant.
     * @details The guarded motion controller goes along the axis until the part presses on the
     * thread, turns it back until it drops into the thread's start, then turns it on under a
     * light force along the axis while the arm gives way across it, until the torque rises or
     * the part stops advancing; a jam is backed off and tried again. With a pitch of 0 it presses
     * the part on and turns it max_turns (a bayonet). Forces, rates and tries are the controller's.
     * Like guarded(), the controller keeps the arm until the next MoveIt move.
     *
     * @param[in] axis The way the part advances, in the planning frame; any length.
     * @param[in] point A point of the part's own axis, in the planning frame, m: the part turns
     * about it.
     * @param[in] pitch_m The thread's advance per turn, m; 0 for a twist.
     * @param[in] max_turns The most turns of a run-down; a twist's turn.
     * @param[in] right_handed Whether the part turns about the axis by the right-hand rule
     * (clockwise seen against the axis' direction).
     * @param[in] torque_nm The torque about the axis that ends a run-down, and a twist short of
     * its turn, N m; 0 or less for the controller's.
     *
     * @return Whether it seated and how far it got, or why it failed (no guarded controller, a
     * refused switch or goal, a fault, a stop).
     */
    [[nodiscard]] std::expected<Screwed, std::string> screw(
        const Eigen::Vector3d & axis,
        const Eigen::Vector3d & point,
        double pitch_m,
        double max_turns,
        bool right_handed = true,
        double torque_nm = 0.0);

    /// @brief Whether the robot has a guarded motion controller, for guarded() and screw().
    [[nodiscard]] bool hasGuardedController() const noexcept
    {
        return guarded_client_ != nullptr;
    }

    /**
     * @brief Joint positions near the current ones that put the TCP at a pose without collisions.
     * @details The nearest of several answers of MoveIt's IK, each joint without limits turned to
     * the value nearest its current one. Blocks for up to six IK timeouts.
     *
     * @param[in] tcp The TCP's pose in the planning frame.
     *
     * @return The group's joint positions, or why there are none.
     */
    [[nodiscard]] std::expected<JointValues, std::string> ik(const Eigen::Isometry3d & tcp);

    /**
     * @brief Moves the fingers and waits for them to stop.
     *
     * @param[in] joint The gripper joint's target, in its unit (the robot's profile turns an
     * opening into it).
     * @param[in] effort Effort limit, in the controller's units.
     *
     * @return The gripper joint where it stopped, or why the move failed.
     */
    [[nodiscard]] std::expected<double, std::string> gripper(double joint, double effort);

    /**
     * @brief The gripper joint's current position, from the robot's current state.
     * @return The joint value in its unit, or nullopt when no current state comes within a
     * second.
     */
    [[nodiscard]] std::optional<double> gripperJoint();

    /**
     * @brief The TCP's current pose in the planning frame.
     */
    [[nodiscard]] Eigen::Isometry3d tcpPose();

    /**
     * @brief The group's joint positions now, from the robot's current state.
     * @return Positions by joint name, or nullopt when no current state comes within a second.
     */
    [[nodiscard]] std::optional<JointValues> joints();

    /**
     * @brief A joint's position limits, from the robot model.
     * @param[in] joint The joint's name.
     * @return The lower and upper limit, radians or metres, infinite for a joint that turns
     * without limit; nullopt for a joint the model lacks.
     */
    [[nodiscard]] std::optional<std::pair<double, double>> jointLimits(
        const std::string & joint) const;

    /**
     * @brief Stops a move in progress; the blocked call, and the next one, return a failure.
     */
    void stop();

    /**
     * @brief Forgets a stop that no move consumed, before a new skill starts.
     */
    void clearStop();

private:
    enum class Controller : std::uint8_t
    {
        kTrajectory,
        kGuarded,
    };

    [[nodiscard]] std::expected<void, std::string> planAndRun(const char * what);
    // Hands the arm to a controller unless it already has it.
    [[nodiscard]] std::expected<void, std::string> useController(Controller wanted);
    // The guarded motion controller's base frame in the planning frame, or nothing without a
    // state.
    [[nodiscard]] std::optional<Eigen::Isometry3d> planningFromBase();
    // Sends a goal to an action that moves the arm and waits for its result; a stop, or twice
    // the expected time and a margin on the robot's clock, cancels it.
    template <typename ActionT>
    using Finished = typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult;
    template <typename ActionT>
    [[nodiscard]] std::expected<Finished<ActionT>, std::string> runGoal(
        rclcpp_action::Client<ActionT> & client,
        const typename ActionT::Goal & goal,
        double expected_s,
        const typename rclcpp_action::Client<ActionT>::SendGoalOptions & options = {});

    rclcpp::Node::SharedPtr node_;
    MotionSettings settings_;
    moveit::planning_interface::MoveGroupInterface group_;
    rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
    // move_group's planning service and execution action: MoveGroupInterface's own calls wait
    // without a limit, so a planner that never answers would hang a skill.
    rclcpp::Client<moveit_msgs::srv::GetMotionPlan>::SharedPtr plan_client_;
    rclcpp_action::Client<moveit_msgs::action::ExecuteTrajectory>::SharedPtr execute_client_;
    rclcpp_action::Client<control_msgs::action::ParallelGripperCommand>::SharedPtr gripper_client_;
    rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
    rclcpp_action::Client<deft_msgs::action::GuardedMove>::SharedPtr guarded_client_;
    rclcpp_action::Client<deft_msgs::action::ScrewMove>::SharedPtr screw_client_;
    // What the trajectory controller sends the joints, rad by joint name: a plan for a continuous
    // joint is put on the turn it commands. Guarded by commanded_mutex_.
    rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr
        commanded_sub_;
    std::mutex commanded_mutex_;
    std::map<std::string, double> commanded_rad_;
    // The bringup starts the trajectory controller; only this object switches it.
    Controller active_{Controller::kTrajectory};
    std::atomic<bool> stopped_{false};
};

}  // namespace deft_skills
