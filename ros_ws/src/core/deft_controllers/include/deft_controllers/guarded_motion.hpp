#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <ruckig/ruckig.hpp>

#include "deft_estimation/wrench_estimator.hpp"

namespace deft_controllers
{

/** @brief A signal of the estimated external wrench at the tool. */
enum class GuardSignal : std::uint8_t
{
    /// The force against the motion, N: positive when what the tool touches pushes back.
    kForceAgainstMotion,
    /// The force's magnitude, N.
    kForceNorm,
    /// The torque's magnitude, N m.
    kTorqueNorm,
};

/** @brief A condition that stops a guarded move: a signal above, or below, a threshold. */
struct GuardCondition
{
    GuardSignal signal{GuardSignal::kForceAgainstMotion};
    /// Whether the condition holds below the threshold rather than above it.
    bool below{false};
    /// In the signal's unit.
    double threshold{0.0};
};

/**
 * @brief Caps and tuning of guarded moves; the controller's parameters.
 * @details Lengths in metres, angles in radians, times in seconds.
 */
struct GuardedMotionLimits
{
    /// The control period: the time each step advances.
    double cycle_s{0.002};
    /// A goal's speed when it asks for none, and the fastest any goal gets, m/s.
    double default_speed_m_s{0.01};
    double max_speed_m_s{0.05};
    /// Caps of the tool's motion along the line, m/s^2 and m/s^3; a stop brakes under them too.
    double max_acceleration_m_s2{0.5};
    double max_jerk_m_s3{5.0};
    /// Fastest joint command, rad/s: a step needing more is scaled down as a whole.
    double max_joint_velocity_rad_s{0.5};
    /// Margin kept inside each joint's position limits, rad.
    double joint_limit_margin_rad{0.02};
    /// Largest gap between a joint's command and its measured position before the move faults.
    double max_tracking_error_rad{0.1};
    /// How long the arm stands still before a move to take the wrench's bias, s.
    double tare_s{0.2};
    /// How long a move runs before a condition counts, s.
    double min_elapsed_s{0.05};
    /// Cut-off of the low-pass filter on the wrench, Hz.
    double filter_cutoff_hz{20.0};
    /// Consecutive cycles a condition must hold to stop the move.
    int debounce_cycles{2};
    /// Gains pulling the commanded tool pose back onto the line, 1/s.
    double position_gain{20.0};
    double orientation_gain{20.0};
    /// Gain pulling a redundant arm's joints towards where the move started, 1/s.
    double nullspace_gain{1.0};
    /// Damping of the Jacobian's pseudo-inverse near a singular pose.
    double damping{0.01};
};

/** @brief Why a guarded move ended. */
enum class GuardedOutcome : std::uint8_t
{
    /// It covered its distance with no condition holding.
    kReached,
    /// A condition held.
    kStopped,
    kCanceled,
    /// A bad reading or command: the arm holds.
    kFaulted,
};

/** @brief How a guarded move ended. */
struct GuardedResult
{
    GuardedOutcome outcome{GuardedOutcome::kReached};
    /// Index of the condition that held, or -1.
    int condition{-1};
    /// Travel along the line until the tool came to rest, m.
    double travelled_m{0.0};
    /// The filtered external wrench when the condition held, or at the end: N, then N m, in the
    /// chain's base frame.
    deft_estimation::WrenchEstimator::Wrench wrench{
        deft_estimation::WrenchEstimator::Wrench::Zero()};
    /// Why, for a fault or a refused goal; a static string.
    const char * message{""};
};

/**
 * @class GuardedMotion
 * @brief Moves an arm's tool along a straight line until a force condition holds, then holds it.
 * @details The plain logic of the guarded motion controller, without ROS. A move first holds
 * still for `tare_s` to take the bias of the external wrench (or keeps the previous move's
 * bias), then follows a jerk-limited profile along the line at the tool's orientation where it
 * started. Each step estimates the external wrench from the joint torques, filters it, and on
 * the step a condition has held for `debounce_cycles` (after `min_elapsed_s`) switches the
 * profile to a stop under the same caps. Joint commands come from the line by closed-loop
 * inverse kinematics; each is checked (finite, inside the joints' limits less the margin, close
 * to the measured joint) and a failed check holds the arm and faults the move. Holding keeps
 * the last command.
 *
 * @note step() and the calls made between steps (start(), cancel(), takeResult()) allocate
 * nothing and never throw, so a controller calls them from its real-time loop.
 */
class GuardedMotion
{
public:
    /// @brief Most conditions one move may carry.
    static constexpr std::size_t kMaxConditions = 8;

    /**
     * @brief Builds the arm's model from its description.
     * @param[in] urdf The robot description, with the joints' limits.
     * @param[in] base_link First link of the chain: lines, poses and wrenches are in its frame.
     * @param[in] tip_link The tool's link, whose origin moves along the line.
     * @param[in] limits Caps and tuning.
     * @throws std::invalid_argument If the URDF does not parse, holds no such chain, the chain has
     * no joints or more than the wrench model takes, or a cap or time is not positive.
     */
    GuardedMotion(
        const std::string & urdf,
        const std::string & base_link,
        const std::string & tip_link,
        const GuardedMotionLimits & limits);

    /// @brief Number of joints of the chain, in its order from the base.
    [[nodiscard]] std::size_t joints() const noexcept;

    /// @brief The chain's movable joints' names, base to tip.
    [[nodiscard]] const std::vector<std::string> & jointNames() const noexcept
    {
        return joint_names_;
    }

    /**
     * @brief Holds the arm at joint positions, ending any move without a result.
     * @param[in] positions_rad One position per joint, rad.
     */
    void hold(std::span<const double> positions_rad) noexcept;

    /**
     * @brief Starts a move from where the arm is held.
     * @param[in] direction The line's direction in the base frame; any length above 1e-9.
     * @param[in] distance_m The longest travel, m.
     * @param[in] speed_m_s Top speed, m/s; 0 or less for the default, capped at the limit.
     * @param[in] conditions Conditions that stop the move, at most kMaxConditions.
     * @param[in] keep_tare Keeps the previous move's wrench bias instead of taking a new one.
     * @return Nothing, or why the move was refused (a static string): a move is running, the
     * request is bad, or keep_tare without an earlier bias.
     */
    [[nodiscard]] std::optional<const char *> start(
        const Eigen::Vector3d & direction,
        double distance_m,
        double speed_m_s,
        std::span<const GuardCondition> conditions,
        bool keep_tare) noexcept;

    /// @brief Brings a running move to rest under the caps; its result says it was cancelled.
    void cancel() noexcept;

    /**
     * @brief Advances by one control period.
     * @param[in] positions_rad Measured position of each joint, rad.
     * @param[in] efforts_nm Measured torque of each joint, N m.
     * @return The position command of each joint, rad, valid until the next call.
     */
    std::span<const double> step(
        std::span<const double> positions_rad, std::span<const double> efforts_nm) noexcept;

    /// @brief Whether a move is taring, moving or stopping.
    [[nodiscard]] bool busy() const noexcept;

    /// @brief The result of the move that ended last, once; nothing before it ends.
    [[nodiscard]] std::optional<GuardedResult> takeResult() noexcept;

    /// @brief Travel along the current or last line so far, m.
    [[nodiscard]] double travelled() const noexcept
    {
        return input_.current_position[0];
    }

    /// @brief The filtered force against the current or last motion, N.
    [[nodiscard]] double forceAgainstMotion() const noexcept;

private:
    enum class Phase : std::uint8_t
    {
        kHolding,
        kTaring,
        kMoving,
        kStopping,
    };

    void finish(GuardedOutcome outcome, const char * message) noexcept;
    void fault(const char * message) noexcept;
    void brake() noexcept;
    [[nodiscard]] ruckig::Result advanceProfile() noexcept;
    [[nodiscard]] bool followLine() noexcept;
    [[nodiscard]] double signal(GuardSignal which) const noexcept;
    [[nodiscard]] int heldCondition() noexcept;

    GuardedMotionLimits limits_;
    std::vector<std::string> joint_names_;
    std::vector<double> lower_rad_;
    std::vector<double> upper_rad_;

    // On the heap: KDL's solvers keep a reference to the chain, which must survive moves.
    std::unique_ptr<KDL::Chain> chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jacobian_;
    std::unique_ptr<deft_estimation::WrenchEstimator> wrench_model_;
    // Sized once, so step() allocates nothing.
    KDL::JntArray command_kdl_;
    KDL::Jacobian jac_;
    std::vector<double> command_rad_;
    std::vector<double> start_rad_;

    // The profile of the travel along the line.
    std::unique_ptr<ruckig::Ruckig<1>> profile_;
    ruckig::InputParameter<1> input_;
    ruckig::OutputParameter<1> output_;

    Phase phase_{Phase::kHolding};
    Eigen::Vector3d direction_{Eigen::Vector3d::UnitZ()};
    KDL::Frame line_start_;
    std::array<GuardCondition, kMaxConditions> conditions_{};
    std::size_t condition_count_{0};
    std::array<int, kMaxConditions> held_cycles_{};
    int tare_cycles_{0};
    int tare_cycles_needed_{1};
    bool has_bias_{false};
    deft_estimation::WrenchEstimator::Wrench bias_{
        deft_estimation::WrenchEstimator::Wrench::Zero()};
    deft_estimation::WrenchEstimator::Wrench tare_sum_{
        deft_estimation::WrenchEstimator::Wrench::Zero()};
    deft_estimation::WrenchEstimator::Wrench filtered_{
        deft_estimation::WrenchEstimator::Wrench::Zero()};
    double filter_alpha_{1.0};
    double elapsed_s_{0.0};
    bool cancelled_{false};
    GuardedResult pending_{};
    std::optional<GuardedResult> result_;
};

}  // namespace deft_controllers
