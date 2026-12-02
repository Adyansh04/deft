#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "deft_robot/gripper_model.hpp"

namespace deft_robot
{
namespace
{

// A prismatic finger (the Piper's): one finger's travel, 0 to 0.035 m, opens the pads twice as far.
GripperModel prismatic()
{
    return {{0.0, 0.035}, {0.0, 0.07}};
}

// A linkage gripper in the 2F-85's manner: the joint closes it, not along a straight line.
GripperModel linkage()
{
    return {{0.0, 0.4, 0.8}, {0.085, 0.05, 0.0}};
}

TEST(GripperModel, PrismaticOpeningIsTwiceTheFingerTravel)
{
    const auto g = prismatic();
    EXPECT_NEAR(g.opening(0.0175), 0.035, 1e-12);
    EXPECT_NEAR(g.joint(0.07), 0.035, 1e-12);
    EXPECT_NEAR(g.joint(0.004), 0.002, 1e-12);
    EXPECT_DOUBLE_EQ(g.minOpening(), 0.0);
    EXPECT_DOUBLE_EQ(g.maxOpening(), 0.07);
    EXPECT_DOUBLE_EQ(g.openJoint(), 0.035);
    EXPECT_DOUBLE_EQ(g.closedJoint(), 0.0);
}

TEST(GripperModel, LinkageClosesAsTheJointGrows)
{
    const auto g = linkage();
    EXPECT_NEAR(g.opening(0.2), 0.0675, 1e-12);  // halfway along the first segment
    EXPECT_NEAR(g.opening(0.6), 0.025, 1e-12);
    EXPECT_NEAR(g.joint(0.0675), 0.2, 1e-12);
    EXPECT_NEAR(g.joint(0.025), 0.6, 1e-12);
    EXPECT_DOUBLE_EQ(g.maxOpening(), 0.085);
    EXPECT_DOUBLE_EQ(g.openJoint(), 0.0);
    EXPECT_DOUBLE_EQ(g.closedJoint(), 0.8);
}

TEST(GripperModel, ClampsOutsideTheTable)
{
    const auto g = linkage();
    EXPECT_DOUBLE_EQ(g.opening(-1.0), 0.085);
    EXPECT_DOUBLE_EQ(g.opening(2.0), 0.0);
    EXPECT_DOUBLE_EQ(g.joint(0.2), 0.0);
    EXPECT_DOUBLE_EQ(g.joint(-0.01), 0.8);
}

TEST(GripperModel, NanStaysNan)
{
    const auto g = prismatic();
    EXPECT_TRUE(std::isnan(g.opening(std::nan(""))));
    EXPECT_TRUE(std::isnan(g.joint(std::nan(""))));
}

TEST(GripperModel, RefusesBadTables)
{
    const auto make = [](std::vector<double> joint, std::vector<double> opening) {
        return GripperModel(std::move(joint), std::move(opening));
    };
    EXPECT_THROW(make({0.0}, {0.0}), std::invalid_argument);
    EXPECT_THROW(make({0.0, 0.1}, {0.0}), std::invalid_argument);
    EXPECT_THROW(make({0.1, 0.0}, {0.0, 0.07}), std::invalid_argument);
    EXPECT_THROW(make({0.0, 0.1, 0.2}, {0.0, 0.05, 0.02}), std::invalid_argument);
    EXPECT_THROW(make({0.0, 0.1}, {0.02, 0.02}), std::invalid_argument);
    EXPECT_THROW(make({0.0, 0.1}, {-0.01, 0.05}), std::invalid_argument);
    EXPECT_THROW(make({0.0, std::nan("")}, {0.0, 0.07}), std::invalid_argument);
}

}  // namespace
}  // namespace deft_robot
