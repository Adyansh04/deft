#pragma once

#include <vector>

namespace piper_robot
{

/**
 * @brief A parallel gripper's opening between its pads as a function of its controlled joint.
 * @details A piecewise-linear table of joint values and the opening at each, so a prismatic finger
 * (the opening grows with the joint) and a linkage gripper (it shrinks as the joint closes it) are
 * described alike. Values outside the table clamp to its ends.
 */
class GripperModel
{
public:
    /**
     * @brief Builds the model from its table.
     * @param[in] joint Joint values in the joint's unit (m or rad), strictly increasing.
     * @param[in] opening_m The opening between the pads at each joint value, metres, not negative,
     * strictly increasing or strictly decreasing.
     * @throws std::invalid_argument If the lists differ in length, hold fewer than two points, or
     * break the rules above.
     */
    GripperModel(std::vector<double> joint, std::vector<double> opening_m);

    /**
     * @brief The opening between the pads at a joint value.
     * @param[in] joint The joint value, in its unit.
     * @return The opening, metres; NaN for a NaN joint value.
     */
    [[nodiscard]] double opening(double joint) const noexcept;

    /**
     * @brief The joint value that gives an opening.
     * @param[in] opening_m The opening between the pads, metres.
     * @return The joint value, in its unit; NaN for a NaN opening.
     */
    [[nodiscard]] double joint(double opening_m) const noexcept;

    /** @brief The narrowest opening, metres. */
    [[nodiscard]] double minOpening() const noexcept;

    /** @brief The widest opening, metres. */
    [[nodiscard]] double maxOpening() const noexcept;

    /** @brief The joint value of the widest opening. */
    [[nodiscard]] double openJoint() const noexcept;

    /** @brief The joint value of the narrowest opening. */
    [[nodiscard]] double closedJoint() const noexcept;

private:
    std::vector<double> joint_;
    std::vector<double> opening_m_;
    // The same table ordered by opening, for the inverse.
    std::vector<double> by_opening_m_;
    std::vector<double> joint_by_opening_;
};

}  // namespace piper_robot
