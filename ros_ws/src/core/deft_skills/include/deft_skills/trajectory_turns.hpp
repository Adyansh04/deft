#pragma once

#include <cmath>
#include <cstddef>
#include <map>
#include <numbers>
#include <string>

#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace deft_skills
{

/**
 * @brief Puts continuous joints' trajectory on the turns their controller commands them on.
 *
 * @details MoveIt plans a continuous joint from its reading, within one turn, while a trajectory
 * controller interpolates from the position it last commanded, which is whole turns away after a
 * trajectory that crossed pi: left so, the joint would spin round to the plan's start. Each joint
 * named in @p commanded_rad has all its points shifted by the whole turns that bring its first
 * point nearest its command; other joints are left as they are.
 *
 * @param[in,out] trajectory The planned trajectory.
 * @param[in] commanded_rad The controller's commanded positions of the continuous joints, rad, by
 *   joint name.
 */
inline void putOnCommandedTurns(
    trajectory_msgs::msg::JointTrajectory & trajectory,
    const std::map<std::string, double> & commanded_rad)
{
    if (trajectory.points.empty())
    {
        return;
    }
    constexpr double kTurnRad = 2.0 * std::numbers::pi;
    for (std::size_t j = 0; j < trajectory.joint_names.size(); ++j)
    {
        const auto command = commanded_rad.find(trajectory.joint_names[j]);
        if (command == commanded_rad.end() || j >= trajectory.points.front().positions.size())
        {
            continue;
        }
        const double start_rad = trajectory.points.front().positions[j];
        const double shift_rad = kTurnRad * std::round((command->second - start_rad) / kTurnRad);
        if (shift_rad == 0.0)
        {
            continue;
        }
        for (auto & point : trajectory.points)
        {
            if (j < point.positions.size())
            {
                point.positions[j] += shift_rad;
            }
        }
    }
}

}  // namespace deft_skills
