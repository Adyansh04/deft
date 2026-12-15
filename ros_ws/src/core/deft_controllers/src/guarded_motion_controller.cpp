#include "deft_controllers/guarded_motion_controller.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "deft_msgs/action/guarded_move.hpp"
#include "deft_msgs/msg/guard_condition.hpp"

namespace deft_controllers
{

namespace
{

using Action = deft_msgs::action::GuardedMove;
using ScrewAction = deft_msgs::action::ScrewMove;
using ConditionMsg = deft_msgs::msg::GuardCondition;

// The action's constants are the core's enums, so the control loop passes them on unchanged.
static_assert(static_cast<std::uint8_t>(GuardedOutcome::kReached) == Action::Result::REACHED);
static_assert(static_cast<std::uint8_t>(GuardedOutcome::kStopped) == Action::Result::STOPPED);
static_assert(static_cast<std::uint8_t>(GuardedOutcome::kCanceled) == Action::Result::CANCELED);
static_assert(static_cast<std::uint8_t>(GuardedOutcome::kFaulted) == Action::Result::FAULTED);
static_assert(
    static_cast<std::uint8_t>(GuardSignal::kForceAgainstMotion)
    == ConditionMsg::FORCE_AGAINST_MOTION);
static_assert(static_cast<std::uint8_t>(GuardSignal::kForceNorm) == ConditionMsg::FORCE_NORM);
static_assert(static_cast<std::uint8_t>(GuardSignal::kTorqueNorm) == ConditionMsg::TORQUE_NORM);
static_assert(static_cast<std::uint8_t>(ScrewPhase::kContact) == 0);
static_assert(static_cast<std::uint8_t>(ScrewPhase::kBackspin) == 1);
static_assert(static_cast<std::uint8_t>(ScrewPhase::kRunDown) == 2);
static_assert(static_cast<std::uint8_t>(ScrewPhase::kBackOff) == 3);

std::uint8_t screwOutcome(GuardedOutcome outcome)
{
    switch (outcome)
    {
        case GuardedOutcome::kSeated:
            return ScrewAction::Result::SEATED;
        case GuardedOutcome::kStuck:
            return ScrewAction::Result::STUCK;
        case GuardedOutcome::kCanceled:
            return ScrewAction::Result::CANCELED;
        default:
            return ScrewAction::Result::FAULTED;
    }
}

void fillWrench(const GuardedResult & result, geometry_msgs::msg::Wrench & wrench)
{
    wrench.force.x = result.wrench(0);
    wrench.force.y = result.wrench(1);
    wrench.force.z = result.wrench(2);
    wrench.torque.x = result.wrench(3);
    wrench.torque.y = result.wrench(4);
    wrench.torque.z = result.wrench(5);
}

// How often a goal's result and feedback go out from the action server's side.
constexpr auto kGoalPeriod = std::chrono::milliseconds(20);
// Room for any result message, so the control loop fills it without allocating.
constexpr std::size_t kMessageCapacity = 256;
constexpr double kNoReading = std::numeric_limits<double>::quiet_NaN();

}  // namespace

controller_interface::CallbackReturn GuardedMotionController::on_init()
{
    const GuardedMotionLimits defaults;
    try
    {
        auto_declare<std::vector<std::string>>("joints", {});
        auto_declare<std::string>("base_link", "");
        auto_declare<std::string>("tip_link", "");
        auto_declare<double>("default_speed_m_s", defaults.default_speed_m_s);
        auto_declare<double>("max_speed_m_s", defaults.max_speed_m_s);
        auto_declare<double>("max_acceleration_m_s2", defaults.max_acceleration_m_s2);
        auto_declare<double>("max_jerk_m_s3", defaults.max_jerk_m_s3);
        auto_declare<double>("max_joint_velocity_rad_s", defaults.max_joint_velocity_rad_s);
        auto_declare<double>("joint_limit_margin_rad", defaults.joint_limit_margin_rad);
        auto_declare<double>("max_tracking_error_rad", defaults.max_tracking_error_rad);
        auto_declare<double>("tare_s", defaults.tare_s);
        auto_declare<double>("min_elapsed_s", defaults.min_elapsed_s);
        auto_declare<double>("filter_cutoff_hz", defaults.filter_cutoff_hz);
        auto_declare<int>("debounce_cycles", defaults.debounce_cycles);
        auto_declare<double>("position_gain", defaults.position_gain);
        auto_declare<double>("orientation_gain", defaults.orientation_gain);
        auto_declare<double>("nullspace_gain", defaults.nullspace_gain);
        auto_declare<double>("damping", defaults.damping);
        auto_declare<double>("screw_force_n", defaults.screw_force_n);
        auto_declare<double>("screw_turn_rate_rad_s", defaults.screw_turn_rate_rad_s);
        auto_declare<double>("screw_lateral_stiffness_n_m", defaults.screw_lateral_stiffness_n_m);
        auto_declare<double>("screw_torque_nm", defaults.screw_torque_nm);
        auto_declare<double>("screw_max_turn_rate_rad_s", defaults.screw_max_turn_rate_rad_s);
        auto_declare<double>(
            "screw_turn_acceleration_rad_s2", defaults.screw_turn_acceleration_rad_s2);
        auto_declare<double>("screw_admittance_m_s_per_n", defaults.screw_admittance_m_s_per_n);
        auto_declare<double>("screw_max_speed_m_s", defaults.screw_max_speed_m_s);
        auto_declare<double>("screw_max_offset_m", defaults.screw_max_offset_m);
        auto_declare<double>("screw_approach_m", defaults.screw_approach_m);
        auto_declare<int>("screw_tries", defaults.screw_tries);
        auto_declare<double>("feedback_rate_hz", 50.0);
    }
    catch (const std::exception & error)
    {
        RCLCPP_ERROR(get_node()->get_logger(), "Declaring the parameters failed: %s", error.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
GuardedMotionController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & joint : joints_)
    {
        config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    }
    return config;
}

controller_interface::InterfaceConfiguration
GuardedMotionController::state_interface_configuration() const
{
    // Positions first, then torques: update() reads them in this order.
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & joint : joints_)
    {
        config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    }
    for (const auto & joint : joints_)
    {
        config.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
    }
    return config;
}

controller_interface::CallbackReturn GuardedMotionController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    const auto node = get_node();
    const auto logger = node->get_logger();
    joints_ = node->get_parameter("joints").as_string_array();
    const auto base_link = node->get_parameter("base_link").as_string();
    const auto tip_link = node->get_parameter("tip_link").as_string();
    if (get_update_rate() == 0)
    {
        RCLCPP_ERROR(logger, "The controller has no update rate");
        return controller_interface::CallbackReturn::ERROR;
    }

    GuardedMotionLimits limits;
    limits.cycle_s = 1.0 / static_cast<double>(get_update_rate());
    limits.default_speed_m_s = node->get_parameter("default_speed_m_s").as_double();
    limits.max_speed_m_s = node->get_parameter("max_speed_m_s").as_double();
    limits.max_acceleration_m_s2 = node->get_parameter("max_acceleration_m_s2").as_double();
    limits.max_jerk_m_s3 = node->get_parameter("max_jerk_m_s3").as_double();
    limits.max_joint_velocity_rad_s = node->get_parameter("max_joint_velocity_rad_s").as_double();
    limits.joint_limit_margin_rad = node->get_parameter("joint_limit_margin_rad").as_double();
    limits.max_tracking_error_rad = node->get_parameter("max_tracking_error_rad").as_double();
    limits.tare_s = node->get_parameter("tare_s").as_double();
    limits.min_elapsed_s = node->get_parameter("min_elapsed_s").as_double();
    limits.filter_cutoff_hz = node->get_parameter("filter_cutoff_hz").as_double();
    limits.debounce_cycles = static_cast<int>(node->get_parameter("debounce_cycles").as_int());
    limits.position_gain = node->get_parameter("position_gain").as_double();
    limits.orientation_gain = node->get_parameter("orientation_gain").as_double();
    limits.nullspace_gain = node->get_parameter("nullspace_gain").as_double();
    limits.damping = node->get_parameter("damping").as_double();
    limits.screw_force_n = node->get_parameter("screw_force_n").as_double();
    limits.screw_turn_rate_rad_s = node->get_parameter("screw_turn_rate_rad_s").as_double();
    limits.screw_lateral_stiffness_n_m =
        node->get_parameter("screw_lateral_stiffness_n_m").as_double();
    limits.screw_torque_nm = node->get_parameter("screw_torque_nm").as_double();
    limits.screw_max_turn_rate_rad_s = node->get_parameter("screw_max_turn_rate_rad_s").as_double();
    limits.screw_turn_acceleration_rad_s2 =
        node->get_parameter("screw_turn_acceleration_rad_s2").as_double();
    limits.screw_admittance_m_s_per_n =
        node->get_parameter("screw_admittance_m_s_per_n").as_double();
    limits.screw_max_speed_m_s = node->get_parameter("screw_max_speed_m_s").as_double();
    limits.screw_max_offset_m = node->get_parameter("screw_max_offset_m").as_double();
    limits.screw_approach_m = node->get_parameter("screw_approach_m").as_double();
    limits.screw_tries = static_cast<int>(node->get_parameter("screw_tries").as_int());
    const double feedback_rate_hz = node->get_parameter("feedback_rate_hz").as_double();
    if (!(feedback_rate_hz > 0.0))
    {
        RCLCPP_ERROR(logger, "feedback_rate_hz must be positive");
        return controller_interface::CallbackReturn::ERROR;
    }

    try
    {
        motion_ =
            std::make_unique<GuardedMotion>(get_robot_description(), base_link, tip_link, limits);
    }
    catch (const std::exception & error)
    {
        RCLCPP_ERROR(logger, "%s", error.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    if (motion_->jointNames() != joints_)
    {
        std::string chain;
        for (const auto & name : motion_->jointNames())
        {
            chain += (chain.empty() ? "" : ", ") + name;
        }
        RCLCPP_ERROR(
            logger,
            "joints must be the chain's movable joints from %s to %s, in order: %s",
            base_link.c_str(),
            tip_link.c_str(),
            chain.c_str());
        return controller_interface::CallbackReturn::ERROR;
    }

    positions_.assign(joints_.size(), kNoReading);
    efforts_.assign(joints_.size(), kNoReading);
    state_publisher_ = std::make_unique<
        realtime_tools::RealtimePublisher<control_msgs::msg::JointTrajectoryControllerState>>(
        node, "~/controller_state", rclcpp::SystemDefaultsQoS());
    state_.joint_names = joints_;
    state_.reference.positions.assign(joints_.size(), 0.0);
    state_.feedback.positions.assign(joints_.size(), 0.0);
    feedback_every_ = std::max(
        1,
        static_cast<int>(std::lround(static_cast<double>(get_update_rate()) / feedback_rate_hz)));
    result_ = std::make_shared<Action::Result>();
    result_->message.reserve(kMessageCapacity);
    feedback_ = std::make_shared<Action::Feedback>();
    server_ = rclcpp_action::create_server<Action>(
        node,
        "~/guarded_move",
        [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Action::Goal> goal) {
            return onGoal(uuid, goal);
        },
        [this](std::shared_ptr<GoalHandle> goal) { return onCancel(goal); },
        [this](std::shared_ptr<GoalHandle> goal) { onAccepted(goal); });
    screw_result_ = std::make_shared<ScrewAction::Result>();
    screw_result_->message.reserve(kMessageCapacity);
    screw_feedback_ = std::make_shared<ScrewAction::Feedback>();
    screw_server_ = rclcpp_action::create_server<ScrewAction>(
        node,
        "~/screw",
        [this](
            const rclcpp_action::GoalUUID & /*uuid*/,
            std::shared_ptr<const ScrewAction::Goal> goal) { return onScrewGoal(goal); },
        [this](std::shared_ptr<ScrewGoalHandle> /*goal*/) {
            cancel_requested_ = true;
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<ScrewGoalHandle> goal) { onScrewAccepted(goal); });
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GuardedMotionController::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    // Hold where the controller before this one commanded, or where the joints are; a joint
    // without stops on its reading's turn.
    const std::size_t n = joints_.size();
    std::vector<double> hold(n);
    std::vector<double> reading(n, kNoReading);
    for (std::size_t i = 0; i < n; ++i)
    {
        const auto commanded = command_interfaces_[i].get_optional();
        const auto measured = state_interfaces_[i].get_optional();
        if (measured)
        {
            reading[i] = *measured;
        }
        if (commanded && std::isfinite(*commanded))
        {
            hold[i] = *commanded;
        }
        else if (measured && std::isfinite(*measured))
        {
            hold[i] = *measured;
        }
        else
        {
            RCLCPP_ERROR(get_node()->get_logger(), "No position for %s", joints_[i].c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
    }
    motion_->hold(hold, reading);
    running_.reset();
    started_ = nullptr;
    running_screw_.reset();
    started_screw_ = nullptr;
    cancel_requested_ = false;
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GuardedMotionController::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    if (running_)
    {
        result_->outcome = Action::Result::FAULTED;
        result_->condition = -1;
        result_->message = "The controller was deactivated";
        running_->setAborted(result_);
        running_.reset();
    }
    if (running_screw_)
    {
        screw_result_->outcome = ScrewAction::Result::FAULTED;
        screw_result_->message = "The controller was deactivated";
        running_screw_->setAborted(screw_result_);
        running_screw_.reset();
    }
    rt_goal_.set(nullptr);
    rt_screw_.set(nullptr);
    goal_active_ = false;
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type GuardedMotionController::update(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
    RealtimeGoalHandlePtr goal;
    rt_goal_.try_get([&goal](const RealtimeGoalHandlePtr & stored) { goal = stored; });
    if (goal && goal.get() != started_)
    {
        startGoal(goal);
    }
    RealtimeScrewHandlePtr screw;
    rt_screw_.try_get([&screw](const RealtimeScrewHandlePtr & stored) { screw = stored; });
    if (screw && screw.get() != started_screw_)
    {
        startScrew(screw);
    }
    if ((running_ || running_screw_) && cancel_requested_.exchange(false))
    {
        motion_->cancel();
    }

    const std::size_t n = joints_.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        positions_[i] = state_interfaces_[i].get_optional().value_or(kNoReading);
        efforts_[i] = state_interfaces_[n + i].get_optional().value_or(kNoReading);
    }
    const auto command = motion_->step(positions_, efforts_);
    for (std::size_t i = 0; i < n; ++i)
    {
        // A write the interface refuses this cycle leaves the last command in place.
        (void)command_interfaces_[i].set_value(command[i]);
        state_.reference.positions[i] = command[i];
        state_.feedback.positions[i] = positions_[i];
    }
    state_.header.stamp = time;
    // Skipped while the last one is still going out: the publisher's thread never blocks this loop.
    (void)state_publisher_->try_publish(state_);

    if (running_)
    {
        if (const auto result = motion_->takeResult())
        {
            report(*result);
        }
        else if (++cycles_ % feedback_every_ == 0)
        {
            const double travelled = motion_->travelled();
            const double force = motion_->forceAgainstMotion();
            running_->trySetFeedback([travelled, force](Action::Feedback & feedback) {
                feedback.travelled_m = travelled;
                feedback.force_against_motion_n = force;
            });
        }
    }
    if (running_screw_)
    {
        if (const auto result = motion_->takeResult())
        {
            reportScrew(*result);
        }
        else if (++cycles_ % feedback_every_ == 0)
        {
            const ScrewProgress progress = motion_->screwProgress();
            running_screw_->trySetFeedback([progress](ScrewAction::Feedback & feedback) {
                feedback.phase = static_cast<std::uint8_t>(progress.phase);
                feedback.turned_rad = progress.turned_rad;
                feedback.advanced_m = progress.advanced_m;
                feedback.axial_force_n = progress.force_n;
                feedback.torque_nm = progress.torque_nm;
                feedback.offset_m = progress.offset_m;
            });
        }
    }
    return controller_interface::return_type::OK;
}

rclcpp_action::GoalResponse GuardedMotionController::onGoal(
    const rclcpp_action::GoalUUID & /*uuid*/, const std::shared_ptr<const Action::Goal> & goal)
{
    const auto logger = get_node()->get_logger();
    if (get_lifecycle_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
        RCLCPP_WARN(logger, "Guarded move refused: the controller is not active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->stop_when.size() > GuardedMotion::kMaxConditions)
    {
        RCLCPP_WARN(
            logger,
            "Guarded move refused: more than %zu conditions",
            GuardedMotion::kMaxConditions);
        return rclcpp_action::GoalResponse::REJECT;
    }
    for (const auto & condition : goal->stop_when)
    {
        if (condition.signal > ConditionMsg::TORQUE_NORM
            || condition.comparison > ConditionMsg::BELOW)
        {
            RCLCPP_WARN(
                logger, "Guarded move refused: a condition has an unknown signal or comparison");
            return rclcpp_action::GoalResponse::REJECT;
        }
    }
    if (goal_active_.exchange(true))
    {
        RCLCPP_WARN(logger, "Guarded move refused: another one is running");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GuardedMotionController::onCancel(
    const std::shared_ptr<GoalHandle> & /*goal*/)
{
    // One goal runs at a time, so the cancel is for it; the control loop brings it to rest.
    cancel_requested_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void GuardedMotionController::onAccepted(const std::shared_ptr<GoalHandle> & goal)
{
    cancel_requested_ = false;
    auto handle = goal;
    auto rt_goal = std::make_shared<RealtimeGoalHandle>(handle, result_, feedback_);
    rt_goal->execute();
    rt_goal_.set([rt_goal](RealtimeGoalHandlePtr & stored) { stored = rt_goal; });
    goal_timer_.reset();
    goal_timer_ =
        get_node()->create_wall_timer(kGoalPeriod, [rt_goal] { rt_goal->runNonRealtime(); });
}

void GuardedMotionController::startGoal(const RealtimeGoalHandlePtr & goal) noexcept
{
    started_ = goal.get();
    running_ = goal;
    cycles_ = 0;
    const auto request_msg = goal->gh_->get_goal();
    const auto & request = *request_msg;
    const std::size_t count = std::min(request.stop_when.size(), conditions_.size());
    for (std::size_t i = 0; i < count; ++i)
    {
        const auto & condition = request.stop_when[i];
        conditions_[i] = GuardCondition{
            .signal = static_cast<GuardSignal>(condition.signal),
            .below = condition.comparison == ConditionMsg::BELOW,
            .threshold = condition.threshold};
    }
    const Eigen::Vector3d direction(request.direction.x, request.direction.y, request.direction.z);
    if (const auto refused = motion_->start(
            direction,
            request.distance_m,
            request.speed_m_s,
            std::span<const GuardCondition>(conditions_.data(), count),
            request.keep_tare,
            request.compliant))
    {
        GuardedResult result;
        result.outcome = GuardedOutcome::kFaulted;
        result.message = *refused;
        report(result);
    }
}

void GuardedMotionController::report(const GuardedResult & result) noexcept
{
    result_->outcome = static_cast<std::uint8_t>(result.outcome);
    result_->condition = result.condition;
    result_->travelled_m = result.travelled_m;
    fillWrench(result, result_->wrench);
    // Within the capacity reserved at configure: no allocation.
    result_->message.assign(result.message);
    switch (result.outcome)
    {
        case GuardedOutcome::kReached:
        case GuardedOutcome::kStopped:
            running_->setSucceeded(result_);
            break;
        case GuardedOutcome::kCanceled:
            running_->setCanceled(result_);
            break;
        case GuardedOutcome::kFaulted:
        case GuardedOutcome::kSeated:
        case GuardedOutcome::kStuck:
            running_->setAborted(result_);
            break;
    }
    running_.reset();
    rt_goal_.try_set([](RealtimeGoalHandlePtr & stored) { stored.reset(); });
    goal_active_ = false;
}

rclcpp_action::GoalResponse GuardedMotionController::onScrewGoal(
    const std::shared_ptr<const ScrewAction::Goal> & /*goal*/)
{
    const auto logger = get_node()->get_logger();
    if (get_lifecycle_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
        RCLCPP_WARN(logger, "Screw refused: the controller is not active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal_active_.exchange(true))
    {
        RCLCPP_WARN(logger, "Screw refused: another goal is running");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void GuardedMotionController::onScrewAccepted(const std::shared_ptr<ScrewGoalHandle> & goal)
{
    cancel_requested_ = false;
    auto handle = goal;
    auto rt_goal = std::make_shared<RealtimeScrewHandle>(handle, screw_result_, screw_feedback_);
    rt_goal->execute();
    rt_screw_.set([rt_goal](RealtimeScrewHandlePtr & stored) { stored = rt_goal; });
    screw_timer_.reset();
    screw_timer_ =
        get_node()->create_wall_timer(kGoalPeriod, [rt_goal] { rt_goal->runNonRealtime(); });
}

void GuardedMotionController::startScrew(const RealtimeScrewHandlePtr & goal) noexcept
{
    started_screw_ = goal.get();
    running_screw_ = goal;
    cycles_ = 0;
    const auto request_msg = goal->gh_->get_goal();
    const auto & request = *request_msg;
    const ScrewGoal screw{
        .axis = Eigen::Vector3d(request.axis.x, request.axis.y, request.axis.z),
        .point = Eigen::Vector3d(request.point.x, request.point.y, request.point.z),
        .pitch_m = request.pitch_m,
        .right_handed = request.right_handed,
        .max_turns = request.max_turns,
        .axial_force_n = request.axial_force_n,
        .turn_rate_rad_s = request.turn_rate_rad_s,
        .lateral_stiffness_n_m = request.lateral_stiffness_n_m,
        .torque_nm = request.torque_nm,
        .backspin_rad = request.backspin_rad};
    if (const auto refused = motion_->startScrew(screw))
    {
        GuardedResult result;
        result.outcome = GuardedOutcome::kFaulted;
        result.message = *refused;
        reportScrew(result);
    }
}

void GuardedMotionController::reportScrew(const GuardedResult & result) noexcept
{
    screw_result_->outcome = screwOutcome(result.outcome);
    screw_result_->turned_rad = result.turned_rad;
    screw_result_->advanced_m = result.travelled_m;
    fillWrench(result, screw_result_->wrench);
    // Within the capacity reserved at configure: no allocation.
    screw_result_->message.assign(result.message);
    switch (result.outcome)
    {
        case GuardedOutcome::kSeated:
            running_screw_->setSucceeded(screw_result_);
            break;
        case GuardedOutcome::kCanceled:
            running_screw_->setCanceled(screw_result_);
            break;
        default:
            running_screw_->setAborted(screw_result_);
            break;
    }
    running_screw_.reset();
    rt_screw_.try_set([](RealtimeScrewHandlePtr & stored) { stored.reset(); });
    goal_active_ = false;
}

}  // namespace deft_controllers

PLUGINLIB_EXPORT_CLASS(
    deft_controllers::GuardedMotionController, controller_interface::ControllerInterface)
