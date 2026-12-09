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
    /// A screw's force along its axis, N, turn rate, rad/s, stiffness across the axis, N/m, and
    /// the torque about the axis that ends its run-down, N m, when its goal gives none.
    double screw_force_n{3.0};
    double screw_turn_rate_rad_s{0.5};
    double screw_lateral_stiffness_n_m{500.0};
    double screw_torque_nm{0.3};
    /// A screw's fastest turn, rad/s (below max_joint_velocity_rad_s, so the wrist keeps up), and
    /// its turn's acceleration, rad/s^2.
    double screw_max_turn_rate_rad_s{1.0};
    double screw_turn_acceleration_rad_s2{10.0};
    /// A screw's admittance, (m/s)/N: how fast the tool gives way to a force; its fastest such
    /// motion, m/s; the farthest it lets the part off the axis, m.
    double screw_admittance_m_s_per_n{0.001};
    double screw_max_speed_m_s{0.005};
    double screw_max_offset_m{0.002};
    /// How far a screw goes along its axis to touch the thread, m.
    double screw_approach_m{0.01};
    /// Times a screw backs off and tries the thread again before it is stuck.
    int screw_tries{3};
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
    /// A screw: the part stopped advancing after it ran down at least half a turn.
    kSeated,
    /// A screw: no thread within its approach, its most turns without a seat, or its tries ran out.
    kStuck,
};

/** @brief How a guarded move ended. */
struct GuardedResult
{
    GuardedOutcome outcome{GuardedOutcome::kReached};
    /// Index of the condition that held, or -1.
    int condition{-1};
    /// Travel along the line until the tool came to rest, m; a screw's advance along its axis.
    double travelled_m{0.0};
    /// A screw's net turn the way that advances its part, rad.
    double turned_rad{0.0};
    /// The filtered external wrench when the condition held, or at the end: N, then N m, in the
    /// chain's base frame.
    deft_estimation::WrenchEstimator::Wrench wrench{
        deft_estimation::WrenchEstimator::Wrench::Zero()};
    /// Why, for a fault or a refused goal; a static string.
    const char * message{""};
};

/**
 * @brief A screw: the held part turned along a thread with the arm compliant.
 * @details The tool turns about the line through `point` along `axis`: the part's own axis, so a
 * part held off the tool's origin turns in place.
 */
struct ScrewGoal
{
    /// The thread's axis in the base frame, the way the part advances; any length above 1e-9.
    Eigen::Vector3d axis{-Eigen::Vector3d::UnitZ()};
    /// A point of the part's axis where the screw starts, in the base frame, m.
    Eigen::Vector3d point{Eigen::Vector3d::Zero()};
    /// The part's advance per turn, m; 0 for a twist (a bayonet): it presses on, turns max_turns
    /// and is done, with no thread's start to find.
    double pitch_m{0.0};
    /// Right-handed: the part advances turning about the axis by the right-hand rule.
    bool right_handed{true};
    /// The most turns of a run-down.
    double max_turns{0.0};
    /// Force along the axis, N; turn rate, rad/s; stiffness across the axis, N/m; torque about the
    /// axis that ends a run-down, N m; how far the thread's start is looked for turning back, rad:
    /// 0 for the controller's defaults (a whole turn back for the start).
    double axial_force_n{0.0};
    double turn_rate_rad_s{0.0};
    double lateral_stiffness_n_m{0.0};
    double torque_nm{0.0};
    double backspin_rad{0.0};
};

/** @brief What a screw is doing. */
enum class ScrewPhase : std::uint8_t
{
    /// Going along the axis until the part presses on the thread.
    kContact,
    /// Turning the unscrew way until the part drops into the thread's start.
    kBackspin,
    /// Turning the screw way, following the thread.
    kRunDown,
    /// Turning a quarter turn against the turn that jammed, without pressing, before it tries
    /// again.
    kBackOff,
};

/**
 * @brief Where a screw is: its phase, net turn the screw way, rad, and advance, m; the force the
 * arm presses along the axis, N, and its torque about the axis the screw way, N m (filtered
 * estimates); how far the tool has given way across the axis, m.
 */
struct ScrewProgress
{
    ScrewPhase phase{ScrewPhase::kContact};
    double turned_rad{0.0};
    double advanced_m{0.0};
    double force_n{0.0};
    double torque_nm{0.0};
    double offset_m{0.0};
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
     * @param[in] measured_rad The joints' readings, rad, or none: a joint without stops is held on
     * its reading's turn, where ros2_control's command limits take its command from.
     */
    void hold(
        std::span<const double> positions_rad, std::span<const double> measured_rad = {}) noexcept;

    /**
     * @brief Starts a move from where the arm is held.
     * @param[in] direction The line's direction in the base frame; any length above 1e-9.
     * @param[in] distance_m The longest travel, m.
     * @param[in] speed_m_s Top speed, m/s; 0 or less for the default, capped at the limit.
     * @param[in] conditions Conditions that stop the move, at most kMaxConditions.
     * @param[in] keep_tare Keeps the previous move's wrench bias instead of taking a new one.
     * @param[in] compliant Gives way across the line as a screw does: on a spring of
     * screw_lateral_stiffness_n_m back to the line, at screw_admittance_m_s_per_n and up to
     * screw_max_offset_m off it.
     * @return Nothing, or why the move was refused (a static string): a move is running, the
     * request is bad, or keep_tare without an earlier bias.
     */
    [[nodiscard]] std::optional<const char *> start(
        const Eigen::Vector3d & direction,
        double distance_m,
        double speed_m_s,
        std::span<const GuardCondition> conditions,
        bool keep_tare,
        bool compliant = false) noexcept;

    /**
     * @brief Starts a screw from where the arm is held: the part is turned along a thread while
     * the arm holds a force along the axis and gives way across it.
     * @details After the tare the tool goes along the axis until the part presses on the thread,
     * turns back to find the thread's start (the part drops into it), then turns on under the
     * force: the axial position follows the force, the lateral position the forces across the
     * axis, so the thread centres the part. A run-down that stops (the torque about the axis
     * reaches the goal's, or the part stops advancing) after half a turn or more ends kSeated;
     * one that stops earlier backs off a quarter turn and tries again, up to the limits'
     * screw_tries, then ends kStuck, as does one that turns max_turns. A twist (pitch 0) presses
     * on, turns max_turns and ends kSeated, or kStuck when held back earlier. Every turn ramps under
     * screw_turn_acceleration_rad_s2; travelled_m and turned_rad of the result give the net
     * advance and turn.
     * @param[in] goal The screw.
     * @return Nothing, or why it was refused (a static string): a move is running or the goal is
     * bad.
     */
    [[nodiscard]] std::optional<const char *> startScrew(const ScrewGoal & goal) noexcept;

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

    /// @brief The filtered force against the current or last motion, N; a screw's along its axis.
    [[nodiscard]] double forceAgainstMotion() const noexcept;

    /// @brief Where the current or last screw is.
    [[nodiscard]] ScrewProgress screwProgress() const noexcept;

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
    [[nodiscard]] bool trackPose(
        const KDL::Frame & target, const Eigen::Matrix<double, 6, 1> & feedforward) noexcept;
    void stepScrew() noexcept;
    void enterScrewPhase(ScrewPhase phase) noexcept;
    void endScrew(GuardedOutcome outcome, const char * message) noexcept;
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
    // The joints a redundant arm's spare motion is pulled towards, where the move started, and
    // how fast they move (a screw turns its wrist's).
    std::vector<double> posture_rad_;
    std::vector<double> posture_rate_rad_s_;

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

    // A screw, when one runs instead of a line. Turns count the way that advances the part, and
    // the advance and the give across the axis (base frame) are from where it started.
    struct Screw
    {
        ScrewGoal goal;
        ScrewPhase phase{ScrewPhase::kContact};
        // The turn about the axis that advances the part: +1 or -1.
        double sign{1.0};
        double turn_rad{0.0};
        double rate_rad_s{0.0};
        double advance_m{0.0};
        Eigen::Vector3d give_m{Eigen::Vector3d::Zero()};
        // Where the phase began, or for a backspin the least advance it saw; the run-down's last
        // progress check; where the run-down began.
        double phase_turn_rad{0.0};
        double phase_advance_m{0.0};
        double check_turn_rad{0.0};
        double check_advance_m{0.0};
        double run_turn_rad{0.0};
        double run_advance_m{0.0};
        int contact_cycles{0};
        int resist_cycles{0};
        int tries{0};
        // The way a back-off turns: against the turn that jammed.
        double backoff_sign{-1.0};
        // The tool's origin from the goal's point where the screw started, m.
        Eigen::Vector3d lever_m{Eigen::Vector3d::Zero()};
        // The joint that turns the tool about the axis (a wrist roll), or -1, and its turn per
        // turn of the tool, so the posture turns with the tool.
        int roll_joint{-1};
        double roll_ratio{0.0};
        double roll_start_rad{0.0};
    };
    // The torque the arm exerts about the part's axis the screw way, N m.
    [[nodiscard]] double screwTorque() const noexcept;
    bool screwing_{false};
    Screw screw_{};
    // Whether a line gives way across it, and how far it has, base frame, m.
    bool line_compliant_{false};
    Eigen::Vector3d line_give_m_{Eigen::Vector3d::Zero()};
    // Where the screw puts the tool's origin, base frame, m.
    Eigen::Vector3d tool_m_{Eigen::Vector3d::Zero()};
    GuardedResult pending_{};
    std::optional<GuardedResult> result_;
};

}  // namespace deft_controllers
