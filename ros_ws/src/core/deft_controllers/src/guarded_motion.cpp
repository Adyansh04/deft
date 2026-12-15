#include "deft_controllers/guarded_motion.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>

#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/joint.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <ruckig/ruckig.hpp>
#include <urdf/model.hpp>

namespace deft_controllers
{

namespace
{

using deft_estimation::WrenchEstimator;
using Joints = WrenchEstimator::Joints;
// Bounded sizes keep Eigen's storage and products off the heap.
using JacobianMatrix = Eigen::Matrix<double, 6, Eigen::Dynamic, 0, 6, WrenchEstimator::kMaxJoints>;
using JointSquare = Eigen::Matrix<
    double,
    Eigen::Dynamic,
    Eigen::Dynamic,
    0,
    WrenchEstimator::kMaxJoints,
    WrenchEstimator::kMaxJoints>;

constexpr double kTwoPi = 2.0 * std::numbers::pi;
// A screw touches the thread once the force along its axis reaches this share of the goal's.
constexpr double kContactShare = 0.7;
// A backspin that lets the part drop by this share of a pitch has passed the thread's start.
constexpr double kDropShare = 0.25;
// A run-down checks its advance every eighth of a turn: below this share of the thread's
// advance it has stalled.
constexpr double kCheckRad = std::numbers::pi / 4.0;
constexpr double kStallShare = 0.5;
// A run-down that stops before half a turn, or having advanced less than this share of the
// thread's advance, is a jam, not a seat.
constexpr double kMinRunDownRad = std::numbers::pi;
constexpr double kSeatShare = 0.5;
// A back-off turns a quarter turn the unscrew way.
constexpr double kBackOffRad = std::numbers::pi / 2.0;
// A joint whose axis is this parallel to the screw's turns the tool about it: a wrist roll.
constexpr double kParallel = 0.99;
// Static, so a fault names its joint without allocating.
constexpr std::array<const char *, deft_estimation::WrenchEstimator::kMaxJoints> kNotFollowing{
    "Joint 1 does not follow its commands",
    "Joint 2 does not follow its commands",
    "Joint 3 does not follow its commands",
    "Joint 4 does not follow its commands",
    "Joint 5 does not follow its commands",
    "Joint 6 does not follow its commands",
    "Joint 7 does not follow its commands",
    "Joint 8 does not follow its commands"};

void requirePositive(double value, const char * what)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(std::string(what) + " must be positive");
    }
}

void requireNonNegative(double value, const char * what)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        throw std::invalid_argument(std::string(what) + " must not be negative");
    }
}

void checkLimits(const GuardedMotionLimits & limits)
{
    requirePositive(limits.cycle_s, "cycle_s");
    requirePositive(limits.default_speed_m_s, "default_speed_m_s");
    requirePositive(limits.max_speed_m_s, "max_speed_m_s");
    requirePositive(limits.max_acceleration_m_s2, "max_acceleration_m_s2");
    requirePositive(limits.max_jerk_m_s3, "max_jerk_m_s3");
    requirePositive(limits.max_joint_velocity_rad_s, "max_joint_velocity_rad_s");
    requirePositive(limits.max_tracking_error_rad, "max_tracking_error_rad");
    requirePositive(limits.filter_cutoff_hz, "filter_cutoff_hz");
    requireNonNegative(limits.joint_limit_margin_rad, "joint_limit_margin_rad");
    requireNonNegative(limits.tare_s, "tare_s");
    requireNonNegative(limits.min_elapsed_s, "min_elapsed_s");
    requireNonNegative(limits.position_gain, "position_gain");
    requireNonNegative(limits.orientation_gain, "orientation_gain");
    requireNonNegative(limits.nullspace_gain, "nullspace_gain");
    requireNonNegative(limits.damping, "damping");
    requirePositive(limits.screw_force_n, "screw_force_n");
    requirePositive(limits.screw_turn_rate_rad_s, "screw_turn_rate_rad_s");
    requirePositive(limits.screw_lateral_stiffness_n_m, "screw_lateral_stiffness_n_m");
    requirePositive(limits.screw_torque_nm, "screw_torque_nm");
    requirePositive(limits.screw_max_turn_rate_rad_s, "screw_max_turn_rate_rad_s");
    requirePositive(limits.screw_turn_acceleration_rad_s2, "screw_turn_acceleration_rad_s2");
    requirePositive(limits.screw_admittance_m_s_per_n, "screw_admittance_m_s_per_n");
    requirePositive(limits.screw_max_speed_m_s, "screw_max_speed_m_s");
    requirePositive(limits.screw_max_offset_m, "screw_max_offset_m");
    requirePositive(limits.screw_approach_m, "screw_approach_m");
    if (limits.debounce_cycles < 1)
    {
        throw std::invalid_argument("debounce_cycles must be at least 1");
    }
    if (limits.screw_tries < 0)
    {
        throw std::invalid_argument("screw_tries must not be negative");
    }
}

}  // namespace

GuardedMotion::GuardedMotion(
    const std::string & urdf,
    const std::string & base_link,
    const std::string & tip_link,
    const GuardedMotionLimits & limits)
    : limits_(limits)
{
    checkLimits(limits_);
    KDL::Tree tree;
    KDL::Chain chain;
    if (!kdl_parser::treeFromString(urdf, tree) || !tree.getChain(base_link, tip_link, chain))
    {
        throw std::invalid_argument(
            "The robot description has no chain from " + base_link + " to " + tip_link);
    }
    const unsigned int n = chain.getNrOfJoints();
    if (n == 0 || n > static_cast<unsigned int>(WrenchEstimator::kMaxJoints))
    {
        throw std::invalid_argument(
            "The chain from " + base_link + " to " + tip_link + " has " + std::to_string(n)
            + " joints; it may have 1 to " + std::to_string(WrenchEstimator::kMaxJoints));
    }
    urdf::Model model;
    if (!model.initString(urdf))
    {
        throw std::invalid_argument("The robot description does not parse as a URDF");
    }
    for (const auto & segment : chain.segments)
    {
        if (segment.getJoint().getType() == KDL::Joint::Fixed)
        {
            continue;
        }
        const auto & name = segment.getJoint().getName();
        const auto joint = model.getJoint(name);
        constexpr double kUnbounded = std::numeric_limits<double>::infinity();
        const bool bounded = joint && joint->limits && joint->type != urdf::Joint::CONTINUOUS;
        joint_names_.push_back(name);
        lower_rad_.push_back(bounded ? joint->limits->lower : -kUnbounded);
        upper_rad_.push_back(bounded ? joint->limits->upper : kUnbounded);
    }

    auto wrench_model = WrenchEstimator::fromUrdf(urdf, base_link, tip_link);
    if (!wrench_model)
    {
        throw std::invalid_argument("The wrench model does not take this chain");
    }
    wrench_model_ = std::make_unique<WrenchEstimator>(std::move(*wrench_model));
    chain_ = std::make_unique<KDL::Chain>(chain);
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(*chain_);
    jacobian_ = std::make_unique<KDL::ChainJntToJacSolver>(*chain_);
    command_kdl_ = KDL::JntArray(n);
    jac_ = KDL::Jacobian(n);
    command_rad_.assign(n, 0.0);
    posture_rad_.assign(n, 0.0);
    posture_rate_rad_s_.assign(n, 0.0);

    profile_ = std::make_unique<ruckig::Ruckig<1>>(limits_.cycle_s);
    // A first-order low-pass, discretised exactly for the control period.
    filter_alpha_ =
        1.0 - std::exp(-2.0 * std::numbers::pi * limits_.filter_cutoff_hz * limits_.cycle_s);
    tare_cycles_needed_ =
        std::max(1, static_cast<int>(std::lround(limits_.tare_s / limits_.cycle_s)));
}

std::size_t GuardedMotion::joints() const noexcept
{
    return command_rad_.size();
}

void GuardedMotion::hold(
    std::span<const double> positions_rad, std::span<const double> measured_rad) noexcept
{
    for (std::size_t i = 0; i < joints() && i < positions_rad.size(); ++i)
    {
        command_rad_[i] = positions_rad[i];
        // ros2_control limits each command against the last, from where the joint read as its
        // controller started: a hold whole turns away spins the joint at its velocity limit.
        if (i < measured_rad.size() && std::isfinite(measured_rad[i]) && std::isinf(lower_rad_[i]))
        {
            command_rad_[i] =
                measured_rad[i]
                + std::remainder(positions_rad[i] - measured_rad[i], 2.0 * std::numbers::pi);
        }
    }
    phase_ = Phase::kHolding;
    screwing_ = false;
    // The arm may have moved since the last move, so its bias is stale.
    has_bias_ = false;
    pending_ = GuardedResult{};
    result_.reset();
}

std::optional<const char *> GuardedMotion::start(
    const Eigen::Vector3d & direction,
    double distance_m,
    double speed_m_s,
    std::span<const GuardCondition> conditions,
    bool keep_tare,
    bool compliant) noexcept
{
    if (busy())
    {
        return "A guarded move is already running";
    }
    const double length = direction.norm();
    if (!std::isfinite(length) || length < 1e-9)
    {
        return "The direction has no length";
    }
    if (!std::isfinite(distance_m) || distance_m <= 0.0)
    {
        return "The distance must be positive";
    }
    if (!std::isfinite(speed_m_s))
    {
        return "The speed is not finite";
    }
    if (conditions.size() > kMaxConditions)
    {
        return "A guarded move takes at most 8 conditions";
    }
    for (const auto & condition : conditions)
    {
        if (!std::isfinite(condition.threshold))
        {
            return "A condition's threshold is not finite";
        }
    }
    if (keep_tare && !has_bias_)
    {
        return "keep_tare needs the bias of an earlier move since the controller started";
    }

    direction_ = direction / length;
    line_compliant_ = compliant;
    line_give_m_.setZero();
    condition_count_ = conditions.size();
    std::copy(conditions.begin(), conditions.end(), conditions_.begin());
    held_cycles_.fill(0);

    const double speed =
        speed_m_s > 0.0 ? std::min(speed_m_s, limits_.max_speed_m_s) : limits_.default_speed_m_s;
    input_.control_interface = ruckig::ControlInterface::Position;
    input_.current_position = {0.0};
    input_.current_velocity = {0.0};
    input_.current_acceleration = {0.0};
    input_.target_position = {distance_m};
    input_.target_velocity = {0.0};
    input_.target_acceleration = {0.0};
    input_.max_velocity = {speed};
    input_.max_acceleration = {limits_.max_acceleration_m_s2};
    input_.max_jerk = {limits_.max_jerk_m_s3};
    profile_->reset();

    for (std::size_t i = 0; i < joints(); ++i)
    {
        command_kdl_(static_cast<unsigned int>(i)) = command_rad_[i];
        posture_rad_[i] = command_rad_[i];
        posture_rate_rad_s_[i] = 0.0;
    }
    fk_->JntToCart(command_kdl_, line_start_);

    elapsed_s_ = 0.0;
    cancelled_ = false;
    pending_ = GuardedResult{};
    result_.reset();
    filtered_.setZero();
    if (keep_tare)
    {
        phase_ = Phase::kMoving;
    }
    else
    {
        tare_sum_.setZero();
        tare_cycles_ = 0;
        phase_ = Phase::kTaring;
    }
    return std::nullopt;
}

std::optional<const char *> GuardedMotion::startScrew(const ScrewGoal & goal) noexcept
{
    if (busy())
    {
        return "A guarded move is already running";
    }
    const double length = goal.axis.norm();
    if (!std::isfinite(length) || length < 1e-9)
    {
        return "The screw's axis has no length";
    }
    if (!std::isfinite(goal.pitch_m) || goal.pitch_m < 0.0)
    {
        return "The screw's pitch must not be negative";
    }
    if (!std::isfinite(goal.max_turns) || goal.max_turns <= 0.0)
    {
        return "The screw's most turns must be positive";
    }
    if (!goal.point.allFinite())
    {
        return "The screw's point is not finite";
    }
    for (const double value :
         {goal.axial_force_n,
          goal.turn_rate_rad_s,
          goal.lateral_stiffness_n_m,
          goal.torque_nm,
          goal.backspin_rad})
    {
        if (!std::isfinite(value) || value < 0.0)
        {
            return "A screw's force, rate, stiffness, torque or backspin is negative or not finite";
        }
    }

    direction_ = goal.axis / length;
    screw_ = Screw{};
    auto & resolved = screw_.goal;
    resolved = goal;
    resolved.axis = direction_;
    const auto or_default = [](double value, double fallback) {
        return value > 0.0 ? value : fallback;
    };
    resolved.axial_force_n = or_default(goal.axial_force_n, limits_.screw_force_n);
    resolved.turn_rate_rad_s = std::min(
        or_default(goal.turn_rate_rad_s, limits_.screw_turn_rate_rad_s),
        limits_.screw_max_turn_rate_rad_s);
    resolved.lateral_stiffness_n_m =
        or_default(goal.lateral_stiffness_n_m, limits_.screw_lateral_stiffness_n_m);
    resolved.torque_nm = or_default(goal.torque_nm, limits_.screw_torque_nm);
    resolved.backspin_rad = or_default(goal.backspin_rad, kTwoPi);
    screw_.sign = goal.right_handed ? 1.0 : -1.0;

    for (std::size_t i = 0; i < joints(); ++i)
    {
        command_kdl_(static_cast<unsigned int>(i)) = command_rad_[i];
        posture_rad_[i] = command_rad_[i];
        posture_rate_rad_s_[i] = 0.0;
    }
    fk_->JntToCart(command_kdl_, line_start_);
    jacobian_->JntToJac(command_kdl_, jac_);
    tool_m_ = Eigen::Vector3d(line_start_.p.x(), line_start_.p.y(), line_start_.p.z());
    screw_.lever_m = tool_m_ - goal.point;
    // A revolute joint's column turns the tool about the joint's axis; a prismatic one's has none.
    for (std::size_t i = joints(); i-- > 0;)
    {
        const double along = jac_.data.col(static_cast<Eigen::Index>(i)).tail<3>().dot(direction_);
        if (std::abs(along) > kParallel)
        {
            screw_.roll_joint = static_cast<int>(i);
            screw_.roll_ratio = 1.0 / along;
            screw_.roll_start_rad = command_rad_[i];
            break;
        }
    }
    enterScrewPhase(ScrewPhase::kContact);
    screwing_ = true;

    // The line's profile stays idle, so travelled() reads zero.
    input_.current_position = {0.0};
    input_.current_velocity = {0.0};
    elapsed_s_ = 0.0;
    cancelled_ = false;
    pending_ = GuardedResult{};
    result_.reset();
    filtered_.setZero();
    tare_sum_.setZero();
    tare_cycles_ = 0;
    phase_ = Phase::kTaring;
    return std::nullopt;
}

void GuardedMotion::cancel() noexcept
{
    if (phase_ == Phase::kTaring)
    {
        pending_.outcome = GuardedOutcome::kCanceled;
        finish(GuardedOutcome::kCanceled, "");
        return;
    }
    if (phase_ == Phase::kMoving)
    {
        cancelled_ = true;
        pending_.outcome = GuardedOutcome::kCanceled;
        brake();
    }
}

bool GuardedMotion::busy() const noexcept
{
    return phase_ != Phase::kHolding;
}

std::optional<GuardedResult> GuardedMotion::takeResult() noexcept
{
    auto out = result_;
    result_.reset();
    return out;
}

double GuardedMotion::forceAgainstMotion() const noexcept
{
    return signal(GuardSignal::kForceAgainstMotion);
}

ScrewProgress GuardedMotion::screwProgress() const noexcept
{
    return {
        .phase = screw_.phase,
        .turned_rad = screw_.turn_rad,
        .advanced_m = screw_.advance_m,
        .force_n = filtered_.head<3>().dot(direction_),
        .torque_nm = screwTorque(),
        .offset_m = screw_.give_m.norm()};
}

double GuardedMotion::screwTorque() const noexcept
{
    // About the part's axis, which has moved with the advance and the give: the wrench is the
    // tool origin's.
    const Eigen::Vector3d centre =
        screw_.goal.point + (direction_ * screw_.advance_m) + screw_.give_m;
    const Eigen::Vector3d lever = tool_m_ - centre;
    return screw_.sign * (filtered_.tail<3>() + lever.cross(filtered_.head<3>())).dot(direction_);
}

std::span<const double> GuardedMotion::step(
    std::span<const double> positions_rad, std::span<const double> efforts_nm) noexcept
{
    const std::size_t n = joints();
    bool finite = positions_rad.size() >= n && efforts_nm.size() >= n;
    for (std::size_t i = 0; finite && i < n; ++i)
    {
        finite = std::isfinite(positions_rad[i]) && std::isfinite(efforts_nm[i]);
    }
    if (phase_ == Phase::kHolding)
    {
        return command_rad_;
    }
    if (!finite)
    {
        fault("A joint's position or torque is missing or not finite");
        return command_rad_;
    }

    const auto raw = wrench_model_->wrench(positions_rad.first(n), efforts_nm.first(n));
    if (phase_ == Phase::kTaring)
    {
        tare_sum_ += raw;
        if (++tare_cycles_ >= tare_cycles_needed_)
        {
            bias_ = tare_sum_ / static_cast<double>(tare_cycles_);
            has_bias_ = true;
            phase_ = Phase::kMoving;
        }
        return command_rad_;
    }

    filtered_ += filter_alpha_ * ((raw - bias_) - filtered_);
    elapsed_s_ += limits_.cycle_s;
    for (std::size_t i = 0; i < n; ++i)
    {
        double error_rad = command_rad_[i] - positions_rad[i];
        // A continuous joint may read within one turn while its command counts on past pi.
        if (std::isinf(lower_rad_[i]))
        {
            error_rad = std::remainder(error_rad, 2.0 * std::numbers::pi);
        }
        if (std::abs(error_rad) > limits_.max_tracking_error_rad)
        {
            fault(kNotFollowing[i]);
            return command_rad_;
        }
    }

    if (screwing_)
    {
        stepScrew();
        return command_rad_;
    }
    if (phase_ == Phase::kMoving)
    {
        if (const int held = heldCondition(); held >= 0)
        {
            pending_.outcome = GuardedOutcome::kStopped;
            pending_.condition = held;
            pending_.wrench = filtered_;
            brake();
        }
    }

    const ruckig::Result profile = advanceProfile();
    if (profile != ruckig::Result::Working && profile != ruckig::Result::Finished)
    {
        fault("The motion profile failed");
        return command_rad_;
    }
    if (!followLine())
    {
        return command_rad_;
    }
    if (profile == ruckig::Result::Finished)
    {
        if (phase_ == Phase::kMoving)
        {
            pending_.wrench = filtered_;
        }
        finish(pending_.outcome, pending_.message);
    }
    return command_rad_;
}

void GuardedMotion::finish(GuardedOutcome outcome, const char * message) noexcept
{
    pending_.outcome = outcome;
    pending_.message = message;
    if (screwing_)
    {
        pending_.travelled_m = screw_.advance_m;
        pending_.turned_rad = screw_.turn_rad;
    }
    else
    {
        pending_.travelled_m = input_.current_position[0];
    }
    result_ = pending_;
    phase_ = Phase::kHolding;
    screwing_ = false;
}

void GuardedMotion::fault(const char * message) noexcept
{
    pending_.condition = -1;
    pending_.wrench = filtered_;
    finish(GuardedOutcome::kFaulted, message);
}

void GuardedMotion::brake() noexcept
{
    // Velocity control to rest: under the acceleration and jerk caps, from the current state.
    input_.control_interface = ruckig::ControlInterface::Velocity;
    input_.target_velocity = {0.0};
    input_.target_acceleration = {0.0};
    phase_ = Phase::kStopping;
}

ruckig::Result GuardedMotion::advanceProfile() noexcept
{
    const ruckig::Result result = profile_->update(input_, output_);
    if (result == ruckig::Result::Working || result == ruckig::Result::Finished)
    {
        output_.pass_to_input(input_);
    }
    return result;
}

bool GuardedMotion::followLine() noexcept
{
    const double travel = input_.current_position[0];
    // Compliant, the tool gives way across the line to the force on it, on a spring back to it, as
    // a screw's tool does across its axis.
    Eigen::Vector3d give_m_s = Eigen::Vector3d::Zero();
    if (line_compliant_ && phase_ == Phase::kMoving)
    {
        const Eigen::Vector3d force_n = filtered_.head<3>();
        const Eigen::Vector3d across_n = force_n - (direction_ * force_n.dot(direction_));
        give_m_s = limits_.screw_admittance_m_s_per_n
                   * (-across_n - (limits_.screw_lateral_stiffness_n_m * line_give_m_));
        const double speed_m_s = give_m_s.norm();
        if (speed_m_s > limits_.screw_max_speed_m_s)
        {
            give_m_s *= limits_.screw_max_speed_m_s / speed_m_s;
        }
    }
    const Eigen::Vector3d give_before_m = line_give_m_;
    line_give_m_ += give_m_s * limits_.cycle_s;
    const double offset_m = line_give_m_.norm();
    if (offset_m > limits_.screw_max_offset_m)
    {
        line_give_m_ *= limits_.screw_max_offset_m / offset_m;
    }
    give_m_s = (line_give_m_ - give_before_m) / limits_.cycle_s;

    const Eigen::Vector3d at = (direction_ * travel) + line_give_m_;
    KDL::Frame target = line_start_;
    target.p = line_start_.p + KDL::Vector(at.x(), at.y(), at.z());
    Eigen::Matrix<double, 6, 1> feedforward = Eigen::Matrix<double, 6, 1>::Zero();
    feedforward.head<3>() = (direction_ * input_.current_velocity[0]) + give_m_s;
    return trackPose(target, feedforward);
}

bool GuardedMotion::trackPose(
    const KDL::Frame & target, const Eigen::Matrix<double, 6, 1> & feedforward) noexcept
{
    const std::size_t n = joints();
    const auto size = static_cast<Eigen::Index>(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        command_kdl_(static_cast<unsigned int>(i)) = command_rad_[i];
    }
    KDL::Frame now;
    fk_->JntToCart(command_kdl_, now);
    jacobian_->JntToJac(command_kdl_, jac_);

    const KDL::Twist error = KDL::diff(now, target);
    Eigen::Matrix<double, 6, 1> twist = feedforward;
    twist.head<3>() +=
        limits_.position_gain * Eigen::Vector3d(error.vel.x(), error.vel.y(), error.vel.z());
    twist.tail<3>() +=
        limits_.orientation_gain * Eigen::Vector3d(error.rot.x(), error.rot.y(), error.rot.z());

    // Damped least squares: qdot = J^T (J J^T + d^2 I)^-1 twist.
    const JacobianMatrix jac = jac_.data;
    const Eigen::Matrix<double, 6, 6> normal =
        jac * jac.transpose()
        + limits_.damping * limits_.damping * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(normal);
    Joints velocity = jac.transpose() * solver.solve(twist);
    if (n > 6)
    {
        // A redundant arm's spare motion keeps it near where the move started.
        const JacobianMatrix weighted = solver.solve(jac);
        const JointSquare projector =
            JointSquare::Identity(size, size) - jac.transpose() * weighted;
        Joints pull(size);
        for (std::size_t i = 0; i < n; ++i)
        {
            pull(static_cast<Eigen::Index>(i)) =
                posture_rate_rad_s_[i]
                + (limits_.nullspace_gain * (posture_rad_[i] - command_rad_[i]));
        }
        velocity += projector * pull;
    }
    const double peak = velocity.cwiseAbs().maxCoeff();
    if (peak > limits_.max_joint_velocity_rad_s)
    {
        velocity *= limits_.max_joint_velocity_rad_s / peak;
    }

    for (std::size_t i = 0; i < n; ++i)
    {
        const double next =
            command_rad_[i] + velocity(static_cast<Eigen::Index>(i)) * limits_.cycle_s;
        if (!std::isfinite(next) || next < lower_rad_[i] + limits_.joint_limit_margin_rad
            || next > upper_rad_[i] - limits_.joint_limit_margin_rad)
        {
            fault("A joint command would leave the joint's limits");
            return false;
        }
    }
    for (std::size_t i = 0; i < n; ++i)
    {
        command_rad_[i] += velocity(static_cast<Eigen::Index>(i)) * limits_.cycle_s;
    }
    return true;
}

void GuardedMotion::enterScrewPhase(ScrewPhase phase) noexcept
{
    auto & screw = screw_;
    screw.phase = phase;
    screw.phase_turn_rad = screw.turn_rad;
    screw.phase_advance_m = screw.advance_m;
    screw.contact_cycles = 0;
    screw.resist_cycles = 0;
    if (phase == ScrewPhase::kRunDown)
    {
        screw.run_turn_rad = screw.turn_rad;
        screw.run_advance_m = screw.advance_m;
        screw.check_turn_rad = screw.turn_rad;
        screw.check_advance_m = screw.advance_m;
    }
}

void GuardedMotion::endScrew(GuardedOutcome outcome, const char * message) noexcept
{
    pending_.outcome = outcome;
    pending_.message = message;
    phase_ = Phase::kStopping;
}

void GuardedMotion::stepScrew() noexcept
{
    auto & screw = screw_;
    const ScrewGoal & goal = screw.goal;
    const double cycle_s = limits_.cycle_s;
    // What the arm exerts: along the axis it presses the part on, about it it drives the part
    // the way that advances it.
    const double pressing_n = filtered_.head<3>().dot(direction_);
    const Eigen::Vector3d across_n = filtered_.head<3>() - direction_ * pressing_n;
    const double torque_nm = screwTorque();

    if (phase_ == Phase::kMoving)
    {
        switch (screw.phase)
        {
            case ScrewPhase::kContact:
                screw.contact_cycles =
                    pressing_n >= kContactShare * goal.axial_force_n ? screw.contact_cycles + 1 : 0;
                if (screw.contact_cycles >= limits_.debounce_cycles)
                {
                    // A twist has no thread whose start to find.
                    enterScrewPhase(
                        goal.pitch_m > 0.0 ? ScrewPhase::kBackspin : ScrewPhase::kRunDown);
                }
                else if (screw.advance_m - screw.phase_advance_m > limits_.screw_approach_m)
                {
                    endScrew(GuardedOutcome::kStuck, "The part met no thread within the approach");
                }
                break;
            case ScrewPhase::kBackspin:
                screw.phase_advance_m = std::min(screw.phase_advance_m, screw.advance_m);
                // Turning back, a part riding the thread turns freely: held back, it is caught.
                screw.resist_cycles = -torque_nm >= goal.torque_nm ? screw.resist_cycles + 1 : 0;
                if (screw.resist_cycles >= limits_.debounce_cycles)
                {
                    screw.backoff_sign = 1.0;
                    enterScrewPhase(ScrewPhase::kBackOff);
                }
                else if (
                    screw.advance_m - screw.phase_advance_m >= kDropShare * goal.pitch_m
                    || screw.phase_turn_rad - screw.turn_rad >= goal.backspin_rad)
                {
                    enterScrewPhase(ScrewPhase::kRunDown);
                }
                break;
            case ScrewPhase::kRunDown:
            {
                screw.resist_cycles = torque_nm >= goal.torque_nm ? screw.resist_cycles + 1 : 0;
                bool stopped = screw.resist_cycles >= limits_.debounce_cycles;
                const double turned_rad = screw.turn_rad - screw.run_turn_rad;
                const double whole_rad = goal.max_turns * kTwoPi;
                if (goal.pitch_m == 0.0)
                {
                    // A twist ends at its turn, or on its stop in the last tenth of it.
                    if (turned_rad >= whole_rad || (stopped && turned_rad >= 0.9 * whole_rad))
                    {
                        endScrew(GuardedOutcome::kSeated, "");
                    }
                    else if (stopped)
                    {
                        endScrew(GuardedOutcome::kStuck, "The twist was held back before its turn");
                    }
                    break;
                }
                const double since_check_rad = screw.turn_rad - screw.check_turn_rad;
                if (since_check_rad >= kCheckRad)
                {
                    const double thread_m = goal.pitch_m * since_check_rad / kTwoPi;
                    stopped =
                        stopped || screw.advance_m - screw.check_advance_m < kStallShare * thread_m;
                    screw.check_turn_rad = screw.turn_rad;
                    screw.check_advance_m = screw.advance_m;
                }
                const double advanced_m = screw.advance_m - screw.run_advance_m;
                if (stopped)
                {
                    if (turned_rad >= kMinRunDownRad
                        && advanced_m >= kSeatShare * goal.pitch_m * turned_rad / kTwoPi)
                    {
                        endScrew(GuardedOutcome::kSeated, "");
                    }
                    else
                    {
                        screw.backoff_sign = -1.0;
                        enterScrewPhase(ScrewPhase::kBackOff);
                    }
                }
                else if (turned_rad >= whole_rad)
                {
                    endScrew(
                        GuardedOutcome::kStuck, "The part turned its most turns without seating");
                }
                break;
            }
            case ScrewPhase::kBackOff:
                if (screw.backoff_sign * (screw.turn_rad - screw.phase_turn_rad) >= kBackOffRad)
                {
                    if (++screw.tries > limits_.screw_tries)
                    {
                        endScrew(GuardedOutcome::kStuck, "The thread did not take in its tries");
                    }
                    else
                    {
                        enterScrewPhase(ScrewPhase::kContact);
                    }
                }
                break;
        }
    }

    // Turn rates count the way that advances the part. A stop, or a cancel, turns to rest.
    double rate_rad_s = 0.0;
    double force_n = goal.axial_force_n;
    bool along_thread = false;
    if (phase_ == Phase::kMoving)
    {
        switch (screw.phase)
        {
            case ScrewPhase::kContact:
                break;
            case ScrewPhase::kBackspin:
                rate_rad_s = -goal.turn_rate_rad_s;
                break;
            case ScrewPhase::kRunDown:
                rate_rad_s = goal.turn_rate_rad_s;
                if (goal.pitch_m == 0.0)
                {
                    // A twist slows down to stop at its turn, not past it.
                    const double left_rad = std::max(
                        0.0, (goal.max_turns * kTwoPi) - (screw.turn_rad - screw.run_turn_rad));
                    rate_rad_s = std::min(
                        rate_rad_s,
                        std::sqrt(2.0 * limits_.screw_turn_acceleration_rad_s2 * left_rad));
                }
                along_thread = true;
                break;
            case ScrewPhase::kBackOff:
                // Light: the part follows the thread or comes free of a jam.
                rate_rad_s = screw.backoff_sign * goal.turn_rate_rad_s;
                along_thread = true;
                force_n = 0.0;
                break;
        }
    }
    const double rate_step = limits_.screw_turn_acceleration_rad_s2 * cycle_s;
    screw.rate_rad_s += std::clamp(rate_rad_s - screw.rate_rad_s, -rate_step, rate_step);
    screw.turn_rad += screw.rate_rad_s * cycle_s;

    // Admittance: along the axis the tool gives way until it presses with the force wanted,
    // carried along the thread's advance as it turns; across the axis it gives way to the
    // thread's flanks on a spring back to the axis, so the thread centres the part.
    double advance_m_s = 0.0;
    Eigen::Vector3d give_m_s = Eigen::Vector3d::Zero();
    if (phase_ == Phase::kMoving)
    {
        const double gain = limits_.screw_admittance_m_s_per_n;
        advance_m_s = gain * (force_n - pressing_n);
        if (along_thread)
        {
            advance_m_s += goal.pitch_m * screw.rate_rad_s / kTwoPi;
        }
        advance_m_s =
            std::clamp(advance_m_s, -limits_.screw_max_speed_m_s, limits_.screw_max_speed_m_s);
        give_m_s = gain * (-across_n - goal.lateral_stiffness_n_m * screw.give_m);
        const double speed_m_s = give_m_s.norm();
        if (speed_m_s > limits_.screw_max_speed_m_s)
        {
            give_m_s *= limits_.screw_max_speed_m_s / speed_m_s;
        }
    }
    screw.advance_m += advance_m_s * cycle_s;
    const Eigen::Vector3d give_before_m = screw.give_m;
    screw.give_m += give_m_s * cycle_s;
    const double offset_m = screw.give_m.norm();
    if (offset_m > limits_.screw_max_offset_m)
    {
        screw.give_m *= limits_.screw_max_offset_m / offset_m;
    }
    give_m_s = (screw.give_m - give_before_m) / cycle_s;

    if (screw.roll_joint >= 0)
    {
        const auto roll = static_cast<std::size_t>(screw.roll_joint);
        posture_rad_[roll] =
            screw.roll_start_rad + (screw.roll_ratio * screw.sign * screw.turn_rad);
        posture_rate_rad_s_[roll] = screw.roll_ratio * screw.sign * screw.rate_rad_s;
    }
    // The part turns about its own axis, carried along it and across it: the tool follows.
    const double angle_rad = screw.sign * screw.turn_rad;
    const Eigen::Vector3d centre = goal.point + (direction_ * screw.advance_m) + screw.give_m;
    const Eigen::Vector3d spin = Eigen::AngleAxisd(angle_rad, direction_) * screw.lever_m;
    tool_m_ = centre + spin;
    KDL::Frame target;
    target.p = KDL::Vector(tool_m_.x(), tool_m_.y(), tool_m_.z());
    target.M =
        KDL::Rotation::Rot2(KDL::Vector(direction_.x(), direction_.y(), direction_.z()), angle_rad)
        * line_start_.M;
    const Eigen::Vector3d omega = direction_ * (screw.sign * screw.rate_rad_s);
    Eigen::Matrix<double, 6, 1> feedforward;
    feedforward.head<3>() = (direction_ * advance_m_s) + give_m_s + omega.cross(spin);
    feedforward.tail<3>() = omega;
    if (!trackPose(target, feedforward))
    {
        return;
    }
    // The clamped ramp lands on exactly zero.
    if (phase_ == Phase::kStopping && screw.rate_rad_s == 0.0)
    {
        pending_.wrench = filtered_;
        finish(pending_.outcome, pending_.message);
    }
}

double GuardedMotion::signal(GuardSignal which) const noexcept
{
    switch (which)
    {
        case GuardSignal::kForceAgainstMotion:
            // The wrench is what the arm exerts, so pressing along the motion reads positive.
            return filtered_.head<3>().dot(direction_);
        case GuardSignal::kForceNorm:
            return filtered_.head<3>().norm();
        case GuardSignal::kTorqueNorm:
            return filtered_.tail<3>().norm();
    }
    return 0.0;
}

int GuardedMotion::heldCondition() noexcept
{
    if (elapsed_s_ < limits_.min_elapsed_s)
    {
        return -1;
    }
    for (std::size_t i = 0; i < condition_count_; ++i)
    {
        const auto & condition = conditions_[i];
        const double value = signal(condition.signal);
        const bool holds =
            condition.below ? value < condition.threshold : value > condition.threshold;
        held_cycles_[i] = holds ? held_cycles_[i] + 1 : 0;
        if (held_cycles_[i] >= limits_.debounce_cycles)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}

}  // namespace deft_controllers
