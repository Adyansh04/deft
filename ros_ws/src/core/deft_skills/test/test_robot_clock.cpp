#include "deft_skills/robot_clock.hpp"

#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <rcl/time.h>

namespace
{

using namespace std::chrono_literals;

// A ROS clock that the test sets, as the simulator's /clock does.
class SimClock
{
public:
    SimClock() : clock_(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME))
    {
        EXPECT_EQ(rcl_enable_ros_time_override(clock_->get_clock_handle()), RCL_RET_OK);
        set(100.0);
    }

    void set(double seconds)
    {
        EXPECT_EQ(
            rcl_set_ros_time_override(
                clock_->get_clock_handle(), static_cast<rcl_time_point_value_t>(seconds * 1e9)),
            RCL_RET_OK);
    }

    [[nodiscard]] const rclcpp::Clock::SharedPtr & clock() const
    {
        return clock_;
    }

private:
    rclcpp::Clock::SharedPtr clock_;
};

TEST(RobotDeadline, CountsTheRobotsTimeNotTheWalls)
{
    SimClock sim;
    deft_skills::RobotDeadline deadline(sim.clock(), rclcpp::Duration::from_seconds(1.0));
    // A slow simulator: wall time passes, the robot's barely does.
    std::this_thread::sleep_for(50ms);
    sim.set(100.5);
    EXPECT_FALSE(deadline.passed());
    sim.set(101.1);
    EXPECT_TRUE(deadline.passed());
}

TEST(RobotDeadline, PassesOnceTheRobotsClockStandsStill)
{
    SimClock sim;
    deft_skills::RobotDeadline deadline(sim.clock(), rclcpp::Duration::from_seconds(1.0), 300ms);
    std::this_thread::sleep_for(150ms);
    // A tick restarts the stall's count.
    sim.set(100.01);
    EXPECT_FALSE(deadline.passed());
    std::this_thread::sleep_for(150ms);
    EXPECT_FALSE(deadline.passed());
    std::this_thread::sleep_for(300ms);
    EXPECT_TRUE(deadline.passed());
}

}  // namespace
