#include <gtest/gtest.h>

#include <map>
#include <numbers>
#include <string>

#include "deft_skills/trajectory_turns.hpp"

namespace
{

using deft_skills::putOnCommandedTurns;
using trajectory_msgs::msg::JointTrajectory;
using trajectory_msgs::msg::JointTrajectoryPoint;

constexpr double kTurn = 2.0 * std::numbers::pi;

JointTrajectory plan(double wrist_from, double wrist_to)
{
    JointTrajectory trajectory;
    trajectory.joint_names = {"joint_6", "joint_7"};
    JointTrajectoryPoint first;
    first.positions = {0.5, wrist_from};
    JointTrajectoryPoint last;
    last.positions = {0.6, wrist_to};
    trajectory.points = {first, last};
    return trajectory;
}

TEST(TrajectoryTurns, ShiftsAPlanOntoTheCommandedTurn)
{
    // A trajectory ended at -4.04 rad; the next plan starts from the reading, 2.24 rad.
    auto trajectory = plan(2.24, 0.3);
    putOnCommandedTurns(trajectory, {{"joint_7", -4.04}});
    EXPECT_NEAR(trajectory.points[0].positions[1], 2.24 - kTurn, 1e-9);
    EXPECT_NEAR(trajectory.points[1].positions[1], 0.3 - kTurn, 1e-9);
}

TEST(TrajectoryTurns, ShiftsByAsManyTurnsAsItTakes)
{
    auto trajectory = plan(0.1, 0.2);
    putOnCommandedTurns(trajectory, {{"joint_7", 0.1 + (2.0 * kTurn) + 0.05}});
    EXPECT_NEAR(trajectory.points[0].positions[1], 0.1 + (2.0 * kTurn), 1e-9);
}

TEST(TrajectoryTurns, LeavesAPlanOnItsTurnAndOtherJointsAlone)
{
    auto trajectory = plan(2.24, 0.3);
    putOnCommandedTurns(trajectory, {{"joint_7", 2.0}});
    EXPECT_DOUBLE_EQ(trajectory.points[0].positions[1], 2.24);
    EXPECT_DOUBLE_EQ(trajectory.points[1].positions[1], 0.3);
    EXPECT_DOUBLE_EQ(trajectory.points[0].positions[0], 0.5);
}

TEST(TrajectoryTurns, IgnoresAnEmptyPlanAndUnknownJoints)
{
    JointTrajectory empty;
    putOnCommandedTurns(empty, {{"joint_7", 7.0}});
    EXPECT_TRUE(empty.points.empty());
    auto trajectory = plan(2.24, 0.3);
    putOnCommandedTurns(trajectory, {{"joint_9", -4.04}});
    EXPECT_DOUBLE_EQ(trajectory.points[0].positions[1], 2.24);
}

}  // namespace
