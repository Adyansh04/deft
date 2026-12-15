#include "deft_skills/arm_motion.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "deft_skills/robot_clock.hpp"
#include "deft_skills/srdf_states.hpp"
#include "deft_skills/trajectory_turns.hpp"

#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/utils/moveit_error_code.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace deft_skills
{

namespace
{

// The move_group servers must be up when a skill first moves; the skills node starts with the
// stack, so this only waits out move_group's own start.
constexpr double kServerWaitS = 30.0;
// A move still running at this many times its planned duration, plus the margin, is stopped: a
// jammed arm (a part stuck on its mate) must fail its move rather than wait for ever. Both count
// on the robot's clock.
constexpr double kMoveTimeScale = 2.0;
constexpr double kMoveMarginS = 10.0;
// How often a waiting move looks for a stop, wall time, and how long a cancelled guarded move may
// take to come to rest, on the robot's clock.
constexpr auto kGuardedPoll = std::chrono::milliseconds(50);
constexpr double kGuardedCancelWaitS = 5.0;
// IK answers compared to find the configuration nearest the current joints.
constexpr int kIkSamples = 6;

}  // namespace

ArmMotion::ArmMotion(const rclcpp::Node::SharedPtr & node, MotionSettings settings)
    : node_(node)
    , settings_(std::move(settings))
    , group_(
          node,
          settings_.group,
          std::shared_ptr<tf2_ros::Buffer>(),
          rclcpp::Duration::from_seconds(kServerWaitS))
{
    group_.setEndEffectorLink(settings_.tcp_link);
    group_.setPoseReferenceFrame(settings_.planning_frame);
    group_.setPlanningTime(settings_.planning_time_s);
    group_.setNumPlanningAttempts(settings_.attempts);
    // Listening from the start: a monitor started by the first query may not hear the joints in
    // time and leave that query without a state.
    group_.startStateMonitor(0.0);
    ik_client_ = node_->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    plan_client_ = node_->create_client<moveit_msgs::srv::GetMotionPlan>("/plan_kinematic_path");
    execute_client_ = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(
        node_, "/execute_trajectory");
    gripper_client_ = rclcpp_action::create_client<control_msgs::action::ParallelGripperCommand>(
        node_, settings_.gripper_action);
    commanded_sub_ = node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
        "/" + settings_.trajectory_controller + "/controller_state",
        rclcpp::SensorDataQoS(),
        [this](const control_msgs::msg::JointTrajectoryControllerState & msg) {
            const auto & sent = msg.output.positions.size() == msg.joint_names.size()
                                    ? msg.output.positions
                                    : msg.reference.positions;
            if (sent.size() != msg.joint_names.size())
            {
                return;
            }
            const std::scoped_lock lock(commanded_mutex_);
            for (std::size_t i = 0; i < sent.size(); ++i)
            {
                commanded_rad_[msg.joint_names[i]] = sent[i];
            }
        });
    if (!settings_.guarded_controller.empty())
    {
        switch_client_ = node_->create_client<controller_manager_msgs::srv::SwitchController>(
            settings_.controller_manager + "/switch_controller");
        guarded_client_ = rclcpp_action::create_client<deft_msgs::action::GuardedMove>(
            node_, "/" + settings_.guarded_controller + "/guarded_move");
        screw_client_ = rclcpp_action::create_client<deft_msgs::action::ScrewMove>(
            node_, "/" + settings_.guarded_controller + "/screw");
    }
}

std::expected<void, std::string> ArmMotion::planAndRun(const char * what)
{
    if (stopped_.exchange(false))
    {
        return std::unexpected(std::format("{}: stopped", what));
    }
    if (auto taken = useController(Controller::kTrajectory); !taken)
    {
        return std::unexpected(std::format("{}: {}", what, taken.error()));
    }
    if (!plan_client_->wait_for_service(settings_.service_wait)
        || !execute_client_->wait_for_action_server(settings_.service_wait))
    {
        return std::unexpected(std::format("{}: move_group does not plan or execute", what));
    }
    group_.setStartStateToCurrentState();
    auto request = std::make_shared<moveit_msgs::srv::GetMotionPlan::Request>();
    group_.constructMotionPlanRequest(request->motion_plan_request);
    const auto plan_wait = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::duration<double>(settings_.planning_time_s))
                           + settings_.service_wait;
    moveit_msgs::msg::MotionPlanResponse plan;
    // A sampling IK solver (a 7-joint arm's) can land a straight line's waypoint on another
    // branch, which Pilz refuses as a joint jump; a fresh plan usually stays on one.
    for (int attempt = 1; attempt <= settings_.attempts; ++attempt)
    {
        auto future = plan_client_->async_send_request(request);
        if (future.wait_for(plan_wait) != std::future_status::ready)
        {
            plan_client_->remove_pending_request(future);
            return std::unexpected(std::format("{}: move_group did not answer the plan", what));
        }
        plan = future.get()->motion_plan_response;
        if (plan.error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        {
            break;
        }
        if (attempt < settings_.attempts)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "%s: planning failed (%s), planning again",
                what,
                moveit::core::errorCodeToString(plan.error_code).c_str());
        }
    }
    if (plan.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        return std::unexpected(
            std::format(
                "{}: planning failed ({})",
                what,
                moveit::core::errorCodeToString(plan.error_code)));
    }
    const auto & points = plan.trajectory.joint_trajectory.points;
    const double planned_s =
        points.empty() ? 0.0 : rclcpp::Duration(points.back().time_from_start).seconds();
    moveit_msgs::action::ExecuteTrajectory::Goal goal;
    goal.trajectory = plan.trajectory;
    std::map<std::string, double> continuous_rad;
    {
        const std::scoped_lock lock(commanded_mutex_);
        for (const auto & joint : goal.trajectory.joint_trajectory.joint_names)
        {
            const auto limits = jointLimits(joint);
            const auto command = commanded_rad_.find(joint);
            if (limits && std::isinf(limits->first) && command != commanded_rad_.end())
            {
                continuous_rad.emplace(joint, command->second);
            }
        }
    }
    putOnCommandedTurns(goal.trajectory.joint_trajectory, continuous_rad);
    const auto ran = runGoal(*execute_client_, goal, planned_s);
    if (!ran)
    {
        return std::unexpected(std::format("{}: {}", what, ran.error()));
    }
    if (ran->code != rclcpp_action::ResultCode::SUCCEEDED || !ran->result
        || ran->result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        return std::unexpected(
            std::format(
                "{}: execution failed ({})",
                what,
                ran->result ? moveit::core::errorCodeToString(ran->result->error_code)
                            : std::string("no result")));
    }
    return {};
}

std::expected<void, std::string> ArmMotion::toJoints(
    const JointValues & targets, double velocity_scale)
{
    group_.setMaxVelocityScalingFactor(
        velocity_scale > 0.0 ? velocity_scale : settings_.velocity_scale);
    group_.setMaxAccelerationScalingFactor(settings_.acceleration_scale);
    if (!group_.setJointValueTarget(targets))
    {
        return std::unexpected("joint targets outside the joints' limits");
    }
    group_.setPlanningPipelineId("pilz_industrial_motion_planner");
    group_.setPlannerId("PTP");
    auto ptp = planAndRun("PTP");
    if (ptp)
    {
        return ptp;
    }
    // PTP moves every joint at once and can sweep through an obstacle that OMPL goes round.
    group_.setPlanningPipelineId("ompl");
    group_.setPlannerId("");
    auto ompl = planAndRun("OMPL");
    if (!ompl)
    {
        return std::unexpected(std::format("{}; {}", ptp.error(), ompl.error()));
    }
    return ompl;
}

std::expected<void, std::string> ArmMotion::linear(
    const Eigen::Isometry3d & tcp, double velocity_scale)
{
    group_.setMaxVelocityScalingFactor(
        velocity_scale > 0.0 ? velocity_scale : settings_.velocity_scale);
    group_.setMaxAccelerationScalingFactor(settings_.acceleration_scale);
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = settings_.planning_frame;
    target.pose = tf2::toMsg(tcp);
    group_.setPoseTarget(target, settings_.tcp_link);
    group_.setPlanningPipelineId("pilz_industrial_motion_planner");
    group_.setPlannerId("LIN");
    auto lin = planAndRun("LIN");
    group_.clearPoseTargets();
    return lin;
}

std::expected<JointValues, std::string> ArmMotion::ik(const Eigen::Isometry3d & tcp)
{
    if (!ik_client_->wait_for_service(settings_.service_wait))
    {
        return std::unexpected("compute_ik is not offered: is move_group running?");
    }
    const auto current = group_.getCurrentState(1.0);
    if (!current)
    {
        return std::unexpected("no current robot state");
    }
    auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    auto & ik = request->ik_request;
    ik.group_name = settings_.group;
    ik.ik_link_name = settings_.tcp_link;
    ik.avoid_collisions = true;
    ik.pose_stamped.header.frame_id = settings_.planning_frame;
    ik.pose_stamped.pose = tf2::toMsg(tcp);
    ik.timeout = rclcpp::Duration(settings_.ik_timeout);
    moveit::core::robotStateToRobotStateMsg(*current, ik.robot_state);

    // A sampling solver returns any of an arm's configurations for a pose, often one far from the
    // current joints (an elbow or wrist flipped): of several answers, keep the nearest, its
    // unlimited joints turned to the value nearest their current one. A pose the solver misses
    // within its timeout is not asked again.
    const std::vector<std::string> & names = group_.getJointNames();
    std::optional<JointValues> best;
    double best_cost = std::numeric_limits<double>::infinity();
    std::string error = "compute_ik did not answer";
    for (int sample = 0; sample < kIkSamples; ++sample)
    {
        auto future = ik_client_->async_send_request(request);
        if (future.wait_for(settings_.ik_timeout + settings_.service_wait)
            != std::future_status::ready)
        {
            ik_client_->remove_pending_request(future);
            break;
        }
        const auto response = future.get();
        if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        {
            error = std::format(
                "no IK solution ({})", moveit::core::errorCodeToString(response->error_code));
            break;
        }
        JointValues joints;
        double cost = 0.0;
        const auto & state = response->solution.joint_state;
        for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i)
        {
            if (std::ranges::find(names, state.name[i]) == names.end())
            {
                continue;
            }
            const double now = current->getVariablePosition(state.name[i]);
            double value = state.position[i];
            const auto * model = current->getRobotModel()->getJointModel(state.name[i]);
            if (model != nullptr && !model->getVariableBounds()[0].position_bounded_)
            {
                value = now + std::remainder(value - now, 2.0 * std::numbers::pi);
            }
            joints[state.name[i]] = value;
            cost += (value - now) * (value - now);
        }
        if (cost < best_cost)
        {
            best_cost = cost;
            best = std::move(joints);
        }
    }
    if (!best)
    {
        return std::unexpected(error);
    }
    return *best;
}

std::expected<double, std::string> ArmMotion::gripper(double joint, double effort)
{
    using Command = control_msgs::action::ParallelGripperCommand;
    if (!gripper_client_->wait_for_action_server(settings_.service_wait))
    {
        return std::unexpected(std::format("{} is not offered", settings_.gripper_action));
    }
    Command::Goal goal;
    goal.command.name = {settings_.gripper_joint};
    goal.command.position = {joint};
    goal.command.effort = {effort};
    auto accepted = gripper_client_->async_send_goal(goal);
    if (accepted.wait_for(settings_.service_wait) != std::future_status::ready || !accepted.get())
    {
        return std::unexpected("the gripper controller refused the goal");
    }
    const auto & handle = accepted.get();
    auto result = gripper_client_->async_get_result(handle);
    if (!readyBy(
            result, RobotDeadline(node_->get_clock(), rclcpp::Duration(settings_.gripper_timeout))))
    {
        (void)gripper_client_->async_cancel_goal(handle);
        return std::unexpected("the gripper did not stop in time");
    }
    const auto & wrapped = result.get();
    const auto & state = wrapped.result->state;
    if (state.position.empty())
    {
        return std::unexpected("the gripper's result has no position");
    }
    // A stall on an object is how a grasp ends: it is not a failure.
    return state.position.front();
}

std::optional<double> ArmMotion::gripperJoint()
{
    const moveit::core::RobotStatePtr state = group_.getCurrentState(1.0);
    if (!state)
    {
        return std::nullopt;
    }
    return state->getVariablePosition(settings_.gripper_joint);
}

Eigen::Isometry3d ArmMotion::tcpPose()
{
    Eigen::Isometry3d pose;
    tf2::fromMsg(group_.getCurrentPose(settings_.tcp_link).pose, pose);
    return pose;
}

std::optional<JointValues> ArmMotion::joints()
{
    const moveit::core::RobotStatePtr state = group_.getCurrentState(1.0);
    if (!state)
    {
        return std::nullopt;
    }
    JointValues out;
    for (const auto & name : group_.getJointNames())
    {
        out[name] = state->getVariablePosition(name);
    }
    return out;
}

std::optional<std::pair<double, double>> ArmMotion::jointLimits(const std::string & joint) const
{
    const moveit::core::RobotModelConstPtr model = group_.getRobotModel();
    if (!model || !model->hasJointModel(joint))
    {
        return std::nullopt;
    }
    const moveit::core::VariableBounds & bounds = model->getVariableBounds(joint);
    // MoveIt bounds a continuous joint to one turn, [-pi, pi], though it turns on past it.
    if (!bounds.position_bounded_)
    {
        constexpr double kUnbounded = std::numeric_limits<double>::infinity();
        return std::pair{-kUnbounded, kUnbounded};
    }
    return std::pair{bounds.min_position_, bounds.max_position_};
}

void ArmMotion::stop()
{
    stopped_.store(true);
    group_.stop();
}

std::expected<void, std::string> ArmMotion::useController(Controller wanted)
{
    if (wanted == active_ || !switch_client_)
    {
        return {};
    }
    using Switch = controller_manager_msgs::srv::SwitchController;
    if (!switch_client_->wait_for_service(settings_.service_wait))
    {
        return std::unexpected(
            std::format("{}/switch_controller is not offered", settings_.controller_manager));
    }
    const bool guarded = wanted == Controller::kGuarded;
    const std::string & incoming =
        guarded ? settings_.guarded_controller : settings_.trajectory_controller;
    const std::string & outgoing =
        guarded ? settings_.trajectory_controller : settings_.guarded_controller;
    auto request = std::make_shared<Switch::Request>();
    request->activate_controllers = {incoming};
    request->deactivate_controllers = {outgoing};
    request->strictness = Switch::Request::STRICT;
    request->activate_asap = true;
    request->timeout = rclcpp::Duration(settings_.service_wait);
    auto response = switch_client_->async_send_request(request);
    if (response.wait_for(2 * settings_.service_wait) != std::future_status::ready
        || !response.get()->ok)
    {
        return std::unexpected(
            std::format("the controller manager did not hand the arm to {}", incoming));
    }
    active_ = wanted;
    // A trajectory controller starts again holding the joints' readings: what it commanded
    // before is no longer its command.
    const std::scoped_lock lock(commanded_mutex_);
    commanded_rad_.clear();
    return {};
}

std::expected<GuardedMove, std::string> ArmMotion::guarded(
    const Eigen::Vector3d & direction,
    double distance_m,
    double speed_m_s,
    double force_n,
    bool keep_tare,
    bool compliant)
{
    using Action = deft_msgs::action::GuardedMove;
    using Condition = deft_msgs::msg::GuardCondition;
    if (stopped_.exchange(false))
    {
        return std::unexpected("guarded move: stopped");
    }
    if (!guarded_client_)
    {
        return std::unexpected("guarded move: the robot has no guarded motion controller");
    }
    if (keep_tare && active_ != Controller::kGuarded)
    {
        return std::unexpected("guarded move: no earlier tare to keep");
    }
    const auto planning_from_base = planningFromBase();
    if (!planning_from_base)
    {
        return std::unexpected("guarded move: no current robot state");
    }
    const Eigen::Vector3d along = planning_from_base->linear().transpose() * direction;
    if (auto taken = useController(Controller::kGuarded); !taken)
    {
        return std::unexpected("guarded move: " + taken.error());
    }
    if (!guarded_client_->wait_for_action_server(settings_.service_wait))
    {
        return std::unexpected("guarded move: the guarded motion controller is not offered");
    }

    Action::Goal goal;
    goal.direction.x = along.x();
    goal.direction.y = along.y();
    goal.direction.z = along.z();
    goal.distance_m = distance_m;
    goal.speed_m_s = speed_m_s;
    Condition pressing;
    pressing.signal = Condition::FORCE_AGAINST_MOTION;
    pressing.comparison = Condition::ABOVE;
    pressing.threshold = force_n;
    goal.stop_when = {pressing};
    goal.keep_tare = keep_tare;
    goal.compliant = compliant;
    // At 5 mm/s, slower than any controller's default, a move covers its distance well inside
    // the wait; a jammed one is cancelled.
    const auto finished =
        runGoal(*guarded_client_, goal, distance_m / (speed_m_s > 0.0 ? speed_m_s : 0.005));
    if (!finished)
    {
        return std::unexpected("guarded move: " + finished.error());
    }
    const auto & wrapped = *finished;
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result)
    {
        const bool said = wrapped.result && !wrapped.result->message.empty();
        return std::unexpected(
            "guarded move: " + (said ? wrapped.result->message : std::string("aborted")));
    }
    const auto & force = wrapped.result->wrench.force;
    return GuardedMove{
        .stopped = wrapped.result->outcome == Action::Result::STOPPED,
        .travelled_m = wrapped.result->travelled_m,
        .force_n = planning_from_base->linear() * Eigen::Vector3d(force.x, force.y, force.z)};
}

std::expected<Screwed, std::string> ArmMotion::screw(
    const Eigen::Vector3d & axis,
    const Eigen::Vector3d & point,
    double pitch_m,
    double max_turns,
    bool right_handed,
    double torque_nm)
{
    using Action = deft_msgs::action::ScrewMove;
    if (stopped_.exchange(false))
    {
        return std::unexpected("screw: stopped");
    }
    if (!screw_client_)
    {
        return std::unexpected("screw: the robot has no guarded motion controller");
    }
    const auto planning_from_base = planningFromBase();
    if (!planning_from_base)
    {
        return std::unexpected("screw: no current robot state");
    }
    const Eigen::Vector3d along = planning_from_base->linear().transpose() * axis;
    const Eigen::Vector3d at = planning_from_base->inverse() * point;
    if (auto taken = useController(Controller::kGuarded); !taken)
    {
        return std::unexpected("screw: " + taken.error());
    }
    if (!screw_client_->wait_for_action_server(settings_.service_wait))
    {
        return std::unexpected("screw: the guarded motion controller offers no screw");
    }

    Action::Goal goal;
    goal.axis.x = along.x();
    goal.axis.y = along.y();
    goal.axis.z = along.z();
    goal.point.x = at.x();
    goal.point.y = at.y();
    goal.point.z = at.z();
    goal.pitch_m = pitch_m;
    goal.right_handed = right_handed;
    goal.max_turns = max_turns;
    goal.torque_nm = std::max(torque_nm, 0.0);
    // Four tries of a turn back and max_turns on, at 0.2 rad/s, slower than any controller's
    // default, end well inside the wait.
    constexpr double kSlowestTurnRadS = 0.2;
    constexpr double kTries = 4.0;
    const double expected_s =
        kTries * (max_turns + 1.0) * 2.0 * std::numbers::pi / kSlowestTurnRadS;
    // What the screw does, for the log: each change of phase and every 25th feedback.
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.feedback_callback =
        [this, last_phase = -1, count = 0](
            const rclcpp_action::ClientGoalHandle<Action>::SharedPtr & /*handle*/,
            const std::shared_ptr<const Action::Feedback> & feedback) mutable {
            if (feedback->phase == last_phase && ++count % 25 != 0)
            {
                return;
            }
            last_phase = feedback->phase;
            RCLCPP_INFO(
                node_->get_logger(),
                "Screw: phase %u, %.2f turns, %.1f mm on, %.1f N along, %.2f N m about, %.2f mm "
                "across",
                static_cast<unsigned>(feedback->phase),
                feedback->turned_rad / (2.0 * std::numbers::pi),
                1000.0 * feedback->advanced_m,
                feedback->axial_force_n,
                feedback->torque_nm,
                1000.0 * feedback->offset_m);
        };
    const auto finished = runGoal(*screw_client_, goal, expected_s, options);
    if (!finished)
    {
        return std::unexpected("screw: " + finished.error());
    }
    const auto & result = finished->result;
    if (!result)
    {
        return std::unexpected("screw: no result");
    }
    if (result->outcome != Action::Result::SEATED && result->outcome != Action::Result::STUCK)
    {
        return std::unexpected(
            "screw: " + (result->message.empty() ? std::string("aborted") : result->message));
    }
    return Screwed{
        .seated = result->outcome == Action::Result::SEATED,
        .turned_rad = result->turned_rad,
        .advanced_m = result->advanced_m,
        .why = result->message};
}

std::optional<Eigen::Isometry3d> ArmMotion::planningFromBase()
{
    const auto state = group_.getCurrentState(1.0);
    if (!state)
    {
        return std::nullopt;
    }
    return state->getFrameTransform(settings_.planning_frame).inverse()
           * state->getFrameTransform(settings_.guarded_base_frame);
}

template <typename ActionT>
std::expected<ArmMotion::Finished<ActionT>, std::string> ArmMotion::runGoal(
    rclcpp_action::Client<ActionT> & client,
    const typename ActionT::Goal & goal,
    double expected_s,
    const typename rclcpp_action::Client<ActionT>::SendGoalOptions & options)
{
    auto accepted = client.async_send_goal(goal, options);
    if (accepted.wait_for(settings_.service_wait) != std::future_status::ready || !accepted.get())
    {
        return std::unexpected("the goal was refused");
    }
    const auto handle = accepted.get();
    auto result = client.async_get_result(handle);
    const double limit_s = (kMoveTimeScale * expected_s) + kMoveMarginS;
    RobotDeadline deadline(node_->get_clock(), rclcpp::Duration::from_seconds(limit_s));
    std::optional<std::string> cancelled;
    while (result.wait_for(kGuardedPoll) != std::future_status::ready)
    {
        const bool stop = stopped_.load();
        if (stop || deadline.passed())
        {
            (void)client.async_cancel_goal(handle);
            cancelled = stop ? std::string("stopped")
                             : std::format("still moving after {:.0f} s, stopped", limit_s);
            if (!readyBy(
                    result,
                    RobotDeadline(
                        node_->get_clock(), rclcpp::Duration::from_seconds(kGuardedCancelWaitS))))
            {
                return std::unexpected("the arm did not come to rest after a cancel");
            }
            break;
        }
    }
    auto wrapped = result.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED)
    {
        stopped_.store(false);
        if (cancelled)
        {
            return std::unexpected(*cancelled);
        }
    }
    return wrapped;
}

void ArmMotion::clearStop()
{
    stopped_.store(false);
}

}  // namespace deft_skills
