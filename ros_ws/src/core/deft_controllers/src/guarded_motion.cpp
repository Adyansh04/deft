#include "deft_controllers/guarded_motion.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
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
    if (limits.debounce_cycles < 1)
    {
        throw std::invalid_argument("debounce_cycles must be at least 1");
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
    start_rad_.assign(n, 0.0);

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

void GuardedMotion::hold(std::span<const double> positions_rad) noexcept
{
    for (std::size_t i = 0; i < joints() && i < positions_rad.size(); ++i)
    {
        command_rad_[i] = positions_rad[i];
    }
    phase_ = Phase::kHolding;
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
    bool keep_tare) noexcept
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
        start_rad_[i] = command_rad_[i];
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
            fault("The arm does not follow its commands");
            return command_rad_;
        }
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
    pending_.travelled_m = input_.current_position[0];
    result_ = pending_;
    phase_ = Phase::kHolding;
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
    const std::size_t n = joints();
    const auto size = static_cast<Eigen::Index>(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        command_kdl_(static_cast<unsigned int>(i)) = command_rad_[i];
    }
    KDL::Frame now;
    fk_->JntToCart(command_kdl_, now);
    jacobian_->JntToJac(command_kdl_, jac_);

    const double travel = input_.current_position[0];
    KDL::Frame target = line_start_;
    target.p = line_start_.p + KDL::Vector(direction_.x(), direction_.y(), direction_.z()) * travel;
    const KDL::Twist error = KDL::diff(now, target);
    Eigen::Matrix<double, 6, 1> twist;
    twist.head<3>() =
        direction_ * input_.current_velocity[0]
        + limits_.position_gain * Eigen::Vector3d(error.vel.x(), error.vel.y(), error.vel.z());
    twist.tail<3>() =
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
                limits_.nullspace_gain * (start_rad_[i] - command_rad_[i]);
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
