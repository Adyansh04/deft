#include "piper_robot/gripper_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace piper_robot
{
namespace
{

bool strictlyIncreasing(const std::vector<double> & values)
{
    return std::ranges::adjacent_find(values, std::ranges::greater_equal{}) == values.end();
}

bool strictlyDecreasing(const std::vector<double> & values)
{
    return std::ranges::adjacent_find(values, std::ranges::less_equal{}) == values.end();
}

// ys at x on the polyline through (xs, ys), xs strictly increasing; clamped to its ends.
double interpolate(
    const std::vector<double> & xs, const std::vector<double> & ys, double x) noexcept
{
    if (std::isnan(x))
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (x <= xs.front())
    {
        return ys.front();
    }
    if (x >= xs.back())
    {
        return ys.back();
    }
    const auto i = static_cast<std::size_t>(std::ranges::upper_bound(xs, x) - xs.begin());
    const double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[i - 1] + (t * (ys[i] - ys[i - 1]));
}

}  // namespace

GripperModel::GripperModel(std::vector<double> joint, std::vector<double> opening_m)
    : joint_(std::move(joint)), opening_m_(std::move(opening_m))
{
    if (joint_.size() != opening_m_.size() || joint_.size() < 2)
    {
        throw std::invalid_argument(
            std::format(
                "gripper opening table: {} joint values and {} openings; it needs two or more of "
                "each, as many of one as of the other",
                joint_.size(),
                opening_m_.size()));
    }
    const auto finite = [](double v) {
        return std::isfinite(v);
    };
    if (!std::ranges::all_of(joint_, finite) || !std::ranges::all_of(opening_m_, finite))
    {
        throw std::invalid_argument("gripper opening table: every value must be finite");
    }
    if (!strictlyIncreasing(joint_))
    {
        throw std::invalid_argument(
            "gripper opening table: the joint values must strictly increase");
    }
    const bool increasing = strictlyIncreasing(opening_m_);
    if (!increasing && !strictlyDecreasing(opening_m_))
    {
        throw std::invalid_argument(
            "gripper opening table: the openings must strictly increase or strictly decrease");
    }
    if (std::ranges::min(opening_m_) < 0.0)
    {
        throw std::invalid_argument("gripper opening table: an opening is negative");
    }
    by_opening_m_ = opening_m_;
    joint_by_opening_ = joint_;
    if (!increasing)
    {
        std::ranges::reverse(by_opening_m_);
        std::ranges::reverse(joint_by_opening_);
    }
}

double GripperModel::opening(double joint) const noexcept
{
    return interpolate(joint_, opening_m_, joint);
}

double GripperModel::joint(double opening_m) const noexcept
{
    return interpolate(by_opening_m_, joint_by_opening_, opening_m);
}

double GripperModel::minOpening() const noexcept
{
    return by_opening_m_.front();
}

double GripperModel::maxOpening() const noexcept
{
    return by_opening_m_.back();
}

double GripperModel::openJoint() const noexcept
{
    return joint_by_opening_.back();
}

double GripperModel::closedJoint() const noexcept
{
    return joint_by_opening_.front();
}

}  // namespace piper_robot
