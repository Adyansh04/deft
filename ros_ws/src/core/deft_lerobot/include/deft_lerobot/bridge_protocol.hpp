#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace deft_lerobot
{

/**
 * @brief The frames of the bridge's ZMQ request-reply protocol with LeRobot's plugins.
 * @details Requests: `observe`; `act` and a frame of joint positions; `release`; `stop` (a skill
 * takes the arm back: `act` is refused until a `release`). Replies: `ok`,
 * for `observe` followed by a frame of the state, a frame of the episode marker (UTF-8 text, empty
 * when none was given) and, for each camera, a frame of its name (UTF-8), one of its image's size
 * and one of the image (rgb8, row by row); or `error` and a frame of UTF-8 text. Numbers are
 * little-endian: positions and the state are float64, an image size two uint32 (height, width).
 * The state is the stamp (s), then the measured position, the commanded position and the effort
 * of each joint (rad, or m for the gripper; N m, or N; NaN for an effort the joints do not report).
 */
namespace protocol
{
inline constexpr std::string_view kObserve = "observe";
inline constexpr std::string_view kAct = "act";
inline constexpr std::string_view kRelease = "release";
inline constexpr std::string_view kStop = "stop";
inline constexpr std::string_view kOk = "ok";
inline constexpr std::string_view kError = "error";
}  // namespace protocol

/**
 * @brief Encodes the state frame of an `observe` reply.
 * @param[in] stamp_s Time of the joint readings, s.
 * @param[in] measured Measured position of each joint.
 * @param[in] commanded Commanded position of each joint, the same count.
 * @param[in] effort Effort of each joint, the same count.
 * @return The frame: 1 + 3 n float64.
 */
[[nodiscard]] std::vector<std::byte> encodeState(
    double stamp_s,
    std::span<const double> measured,
    std::span<const double> commanded,
    std::span<const double> effort);

/**
 * @brief Encodes the image size frame of an `observe` reply.
 * @param[in] height Rows of the image.
 * @param[in] width Columns of the image.
 * @return The frame: two uint32.
 */
[[nodiscard]] std::vector<std::byte> encodeImageSize(std::uint32_t height, std::uint32_t width);

/**
 * @brief Decodes the positions frame of an `act` request.
 * @param[in] frame The frame's bytes.
 * @param[in] joints How many positions the bridge expects.
 * @return The positions, or why the frame is not that: another length, or a non-finite value.
 */
[[nodiscard]] std::expected<std::vector<double>, std::string> decodePositions(
    std::span<const std::byte> frame, std::size_t joints);

/**
 * @brief Joint velocities that bring the joints to target positions, for Servo's joint jog.
 * @param[in] target Target position of each joint, rad.
 * @param[in] measured Measured position of each joint, rad, the same count.
 * @param[in] continuous Whether each joint turns without stops: its error is taken the short way
 * round, so a target a whole turn off its reading does not drive it a turn back. Joints past its
 * end have stops.
 * @param[in] gain Velocity per unit of position error, 1/s.
 * @param[in] max_velocity_rad_s Largest velocity of a joint, rad/s.
 * @return One velocity per joint, rad/s: the gain times the error, clamped to the cap.
 */
[[nodiscard]] std::vector<double> jogVelocities(
    std::span<const double> target,
    std::span<const double> measured,
    const std::vector<bool> & continuous,
    double gain,
    double max_velocity_rad_s);

/**
 * @brief A joint without stops' position with its turns counted, from its next reading.
 * @details Joint states may give such a joint within one turn (a real arm's driver) or count its
 * turns (the simulator); either way the count continues across the half turn.
 * @param[in] counted The position counted so far, rad.
 * @param[in] last_raw The reading it was counted from, rad.
 * @param[in] raw The next reading, rad.
 * @return The position counted on by the shortest change between the readings, rad.
 */
[[nodiscard]] double countTurns(double counted, double last_raw, double raw);

/**
 * @brief The next reference for the arm's position controller on its way to target positions.
 * @details As position drives take a policy's targets, ramped: each joint's reference moves
 * towards its target by at most a step and stays within a lead of the measured position, so a
 * blocked joint presses with a bounded command instead of winding up. Targets count turns as the
 * measured positions do: a joint without stops is turned the long way to a target turns away, as
 * a screw needs.
 * @param[in] target Target position of each joint, rad.
 * @param[in] reference The reference sent last (the measured position as control starts), rad.
 * @param[in] measured Measured position of each joint, rad.
 * @param[in] max_step_rad Largest change of a joint's reference in one step, rad.
 * @param[in] max_lead_rad Farthest a joint's reference may be from its measured position, rad.
 * @return One reference per joint that all three spans have, rad.
 */
[[nodiscard]] std::vector<double> stepReference(
    std::span<const double> target,
    std::span<const double> reference,
    std::span<const double> measured,
    double max_step_rad,
    double max_lead_rad);

/**
 * @brief The force guard: the tool's wrench off its tare, low-passed, over a limit only once it has
 * stayed over for a hold time, so the spikes of a noisy estimate do not stop the arm.
 */
class ForceGuard
{
public:
    /**
     * @param[in] max_force_n Limit of the force off the tare, N; 0 turns that check off.
     * @param[in] max_torque_nm Limit of the torque off the tare, N m; 0 turns that check off.
     * @param[in] cutoff_hz The low-pass filter's cutoff, Hz; 0 filters nothing.
     * @param[in] hold_s How long the filtered wrench must stay over a limit to trip, s.
     */
    ForceGuard(double max_force_n, double max_torque_nm, double cutoff_hz, double hold_s);

    /// @brief Whether either check is on.
    [[nodiscard]] bool enabled() const;

    /// @brief Forgets the tare, the filter and the peaks: the next wrench is the tare.
    void reset();

    /**
     * @brief Takes the next wrench estimate.
     * @param[in] wrench Force (N) then torque (N m) at the tool.
     * @param[in] stamp_s The estimate's time, s; one not after the last is not filtered in.
     * @return Why the arm must stop (a limit exceeded for the hold time), or empty.
     */
    [[nodiscard]] std::string update(const std::array<double, 6> & wrench, double stamp_s);

    /// @brief The largest filtered force off the tare since the reset, N.
    [[nodiscard]] double peakForceN() const
    {
        return peak_force_n_;
    }

    /// @brief The largest filtered torque off the tare since the reset, N m.
    [[nodiscard]] double peakTorqueNm() const
    {
        return peak_torque_nm_;
    }

private:
    double max_force_n_;
    double max_torque_nm_;
    double cutoff_hz_;
    double hold_s_;
    std::optional<std::array<double, 6>> tare_;
    std::array<double, 6> filtered_{};
    double last_s_ = 0.0;
    std::optional<double> over_since_s_;
    double peak_force_n_ = 0.0;
    double peak_torque_nm_ = 0.0;
};

}  // namespace deft_lerobot
