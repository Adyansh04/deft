#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <thread>
#include <utility>

#include <rclcpp/clock.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>

namespace deft_skills
{

/// How often a wait on the robot's clock looks at it, wall time.
inline constexpr auto kRobotClockPoll = std::chrono::milliseconds(10);
/// How long the robot's clock may stand still, wall time, before every deadline on it has passed.
inline constexpr auto kRobotClockStall = std::chrono::seconds(10);

/**
 * @class RobotDeadline
 * @brief A deadline on the robot's clock: a node's, which is the simulator's in simulation
 * (`use_sim_time`) and the system's on the robot.
 * @details The simulator runs as slow as a twentieth of real time while parts touch, so a wait
 * for the arm or a part counts the time they see, not the wall's. A clock that stands still for
 * `stall` of wall time (a stopped simulator) is past every deadline, so no wait outlives it.
 */
class RobotDeadline
{
public:
    /**
     * @param[in] clock The node's clock.
     * @param[in] after How far ahead on it the deadline lies.
     * @param[in] stall How long the clock may stand still, wall time.
     */
    RobotDeadline(
        rclcpp::Clock::SharedPtr clock,
        const rclcpp::Duration & after,
        std::chrono::nanoseconds stall = kRobotClockStall)
        : clock_(std::move(clock)), seen_(clock_->now()), at_(seen_ + after), stall_(stall)
    {}

    /// @brief Whether the clock is past the deadline, or has stood still for the stall time.
    [[nodiscard]] bool passed()
    {
        const rclcpp::Time now = clock_->now();
        const auto wall = std::chrono::steady_clock::now();
        if (now != seen_)
        {
            seen_ = now;
            seen_wall_ = wall;
        }
        return now > at_ || wall - seen_wall_ > stall_;
    }

private:
    rclcpp::Clock::SharedPtr clock_;
    rclcpp::Time seen_;
    rclcpp::Time at_;
    std::chrono::nanoseconds stall_;
    std::chrono::steady_clock::time_point seen_wall_{std::chrono::steady_clock::now()};
};

/**
 * @brief Waits for a future until a deadline on the robot's clock.
 * @tparam Future A std::future or std::shared_future.
 * @param[in] future The future.
 * @param[in] deadline The deadline.
 * @return Whether the future is ready.
 */
template <typename Future>
[[nodiscard]] bool readyBy(const Future & future, RobotDeadline deadline)
{
    while (future.wait_for(kRobotClockPoll) != std::future_status::ready)
    {
        if (deadline.passed())
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Sleeps for a time on the robot's clock, or until the clock stands still.
 * @param[in] clock The node's clock.
 * @param[in] duration How long.
 */
inline void sleepFor(const rclcpp::Clock::SharedPtr & clock, const rclcpp::Duration & duration)
{
    RobotDeadline deadline(clock, duration);
    while (!deadline.passed())
    {
        std::this_thread::sleep_for(kRobotClockPoll);
    }
}

}  // namespace deft_skills
