#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <realtime_tools/realtime_server_goal_handle.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>

#include "deft_controllers/guarded_motion.hpp"
#include "deft_msgs/action/guarded_move.hpp"
#include "deft_msgs/action/screw_move.hpp"

namespace deft_controllers
{

/**
 * @class GuardedMotionController
 * @brief A ros2_control controller that runs guarded moves (deft_msgs/action/GuardedMove) and
 * compliant screws (deft_msgs/action/ScrewMove).
 * @details Claims the position commands of the arm's joints and reads their positions and
 * torques. Active, it holds the arm where the controller before it left it; a goal on
 * `~/guarded_move` moves the tool along a line until one of its conditions holds, then holds it
 * there, and a goal on `~/screw` turns the held part along a thread (GuardedMotion). One goal of
 * either kind runs at a time and the next is refused until it ends; a cancel brings the tool to
 * rest under the caps. A guarded move that ends at its distance or on a condition succeeds, a
 * screw that seats succeeds, a fault or a stuck screw aborts, and the result's outcome says
 * which. Active, it publishes on `~/controller_state` what it commands each joint
 * (`reference`) and where each joint is (`feedback`), as the joint trajectory controller does.
 *
 * Parameters, in the robot's controllers.yaml (deft_controllers' README lists them):
 * `joints`, `base_link`, `tip_link` and the caps and tuning of GuardedMotionLimits.
 */
class GuardedMotionController : public controller_interface::ControllerInterface
{
public:
    controller_interface::CallbackReturn on_init() override;

    [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
        const override;

    [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
        const override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    using Action = deft_msgs::action::GuardedMove;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
    using RealtimeGoalHandle = realtime_tools::RealtimeServerGoalHandle<Action>;
    using RealtimeGoalHandlePtr = std::shared_ptr<RealtimeGoalHandle>;
    using ScrewAction = deft_msgs::action::ScrewMove;
    using ScrewGoalHandle = rclcpp_action::ServerGoalHandle<ScrewAction>;
    using RealtimeScrewHandle = realtime_tools::RealtimeServerGoalHandle<ScrewAction>;
    using RealtimeScrewHandlePtr = std::shared_ptr<RealtimeScrewHandle>;

    rclcpp_action::GoalResponse onGoal(
        const rclcpp_action::GoalUUID & uuid, const std::shared_ptr<const Action::Goal> & goal);
    rclcpp_action::CancelResponse onCancel(const std::shared_ptr<GoalHandle> & goal);
    void onAccepted(const std::shared_ptr<GoalHandle> & goal);

    void startGoal(const RealtimeGoalHandlePtr & goal) noexcept;
    void report(const GuardedResult & result) noexcept;

    rclcpp_action::GoalResponse onScrewGoal(const std::shared_ptr<const ScrewAction::Goal> & goal);
    void onScrewAccepted(const std::shared_ptr<ScrewGoalHandle> & goal);
    void startScrew(const RealtimeScrewHandlePtr & goal) noexcept;
    void reportScrew(const GuardedResult & result) noexcept;

    std::vector<std::string> joints_;
    std::unique_ptr<GuardedMotion> motion_;
    std::vector<double> positions_;
    std::vector<double> efforts_;
    std::array<GuardCondition, GuardedMotion::kMaxConditions> conditions_{};

    rclcpp_action::Server<Action>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr goal_timer_;
    // The accepted goal, handed from the action server's thread to the control loop.
    realtime_tools::RealtimeThreadSafeBox<RealtimeGoalHandlePtr> rt_goal_;
    // Control loop only: the goal the motion runs, and the last one it started, so a finished goal
    // still in the box is never started again.
    RealtimeGoalHandlePtr running_;
    const RealtimeGoalHandle * started_{nullptr};
    std::atomic<bool> goal_active_{false};
    std::atomic<bool> cancel_requested_{false};
    // Filled in the control loop, published by the goal handle's timer.
    Action::Result::SharedPtr result_;
    Action::Feedback::SharedPtr feedback_;
    // The same for screws.
    rclcpp_action::Server<ScrewAction>::SharedPtr screw_server_;
    rclcpp::TimerBase::SharedPtr screw_timer_;
    realtime_tools::RealtimeThreadSafeBox<RealtimeScrewHandlePtr> rt_screw_;
    RealtimeScrewHandlePtr running_screw_;
    const RealtimeScrewHandle * started_screw_{nullptr};
    ScrewAction::Result::SharedPtr screw_result_;
    ScrewAction::Feedback::SharedPtr screw_feedback_;
    int feedback_every_{10};
    int cycles_{0};
    // What the joints are commanded to and where they are, for a recorder of the commands.
    std::unique_ptr<
        realtime_tools::RealtimePublisher<control_msgs::msg::JointTrajectoryControllerState>>
        state_publisher_;
    control_msgs::msg::JointTrajectoryControllerState state_;
};

}  // namespace deft_controllers
