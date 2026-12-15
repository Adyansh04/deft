#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "deft_lerobot/bridge_protocol.hpp"

namespace
{

using deft_lerobot::countTurns;
using deft_lerobot::decodePositions;
using deft_lerobot::encodeImageSize;
using deft_lerobot::encodeState;
using deft_lerobot::ForceGuard;
using deft_lerobot::jogVelocities;
using deft_lerobot::stepReference;

std::vector<std::byte> bytesOf(std::span<const double> values)
{
    std::vector<std::byte> bytes(values.size_bytes());
    std::memcpy(bytes.data(), values.data(), values.size_bytes());
    return bytes;
}

TEST(BridgeProtocol, EncodesTheStampThenMeasuredThenCommandedThenEffort)
{
    const std::array<double, 2> measured{0.1, -0.2};
    const std::array<double, 2> commanded{0.3, 0.035};
    const std::array<double, 2> effort{2.5, -1.0};
    const auto frame = encodeState(12.5, measured, commanded, effort);
    ASSERT_EQ(frame.size(), 7 * sizeof(double));
    std::array<double, 7> values{};
    std::memcpy(values.data(), frame.data(), frame.size());
    EXPECT_EQ(values, (std::array<double, 7>{12.5, 0.1, -0.2, 0.3, 0.035, 2.5, -1.0}));
}

TEST(BridgeProtocol, EncodesTheImageSizeAsHeightThenWidth)
{
    const auto frame = encodeImageSize(480, 640);
    ASSERT_EQ(frame.size(), 2 * sizeof(std::uint32_t));
    std::array<std::uint32_t, 2> size{};
    std::memcpy(size.data(), frame.data(), frame.size());
    EXPECT_EQ(size, (std::array<std::uint32_t, 2>{480, 640}));
}

TEST(BridgeProtocol, DecodesPositions)
{
    const std::array<double, 3> sent{0.5, -1.0, 0.02};
    const auto positions = decodePositions(bytesOf(sent), 3);
    ASSERT_TRUE(positions.has_value());
    EXPECT_EQ(*positions, (std::vector<double>{0.5, -1.0, 0.02}));
}

TEST(BridgeProtocol, RefusesPositionsOfAnotherLengthOrNotFinite)
{
    const std::array<double, 2> two{0.5, -1.0};
    EXPECT_FALSE(decodePositions(bytesOf(two), 3).has_value());
    EXPECT_FALSE(decodePositions(std::span<const std::byte>(), 1).has_value());
    const std::array<double, 2> nan{0.5, std::numeric_limits<double>::quiet_NaN()};
    EXPECT_FALSE(decodePositions(bytesOf(nan), 2).has_value());
    const std::array<double, 2> inf{std::numeric_limits<double>::infinity(), 0.0};
    EXPECT_FALSE(decodePositions(bytesOf(inf), 2).has_value());
}

TEST(BridgeProtocol, JogsTowardsTheTargetUnderTheCap)
{
    const std::array<double, 3> target{1.0, 0.0, -0.1};
    const std::array<double, 3> measured{0.0, 0.0, 0.0};
    const auto velocities = jogVelocities(target, measured, {}, 2.0, 0.5);
    ASSERT_EQ(velocities.size(), 3U);
    EXPECT_DOUBLE_EQ(velocities[0], 0.5);   // 2 rad/s wanted, capped
    EXPECT_DOUBLE_EQ(velocities[1], 0.0);   // there
    EXPECT_DOUBLE_EQ(velocities[2], -0.2);  // rad/s
}

TEST(BridgeProtocol, JogsOnlyTheJointsBothSidesHave)
{
    const std::array<double, 2> target{1.0, 1.0};
    const std::array<double, 1> measured{0.9};
    const auto velocities = jogVelocities(target, measured, {}, 1.0, 1.0);
    ASSERT_EQ(velocities.size(), 1U);
    EXPECT_NEAR(velocities[0], 0.1, 1e-12);
}

TEST(BridgeProtocol, TakesAContinuousJointTheShortWayRound)
{
    // A target just past the half turn, read on the other side: 6.2 rad ahead or 0.083 rad back.
    const std::array<double, 2> target{3.1, 3.1};
    const std::array<double, 2> measured{-3.1, -3.1};
    const auto velocities = jogVelocities(target, measured, {true, false}, 1.0, 10.0);
    ASSERT_EQ(velocities.size(), 2U);
    EXPECT_NEAR(velocities[0], 6.2 - (2.0 * std::numbers::pi), 1e-12);  // back, the short way
    EXPECT_NEAR(velocities[1], 6.2, 1e-12);                             // stops: the long way
}

TEST(BridgeProtocol, StepsTheReferenceTowardsTheTargetByAtMostAStep)
{
    const std::array<double, 3> target{1.0, 0.0, -0.05};
    const std::array<double, 3> zero{0.0, 0.0, 0.0};
    const auto next = stepReference(target, zero, zero, 0.1, 1.0);
    ASSERT_EQ(next.size(), 3U);
    EXPECT_NEAR(next[0], 0.1, 1e-12);    // a step
    EXPECT_NEAR(next[1], 0.0, 1e-12);    // there
    EXPECT_NEAR(next[2], -0.05, 1e-12);  // within a step: the target
}

TEST(BridgeProtocol, KeepsTheReferenceWithinTheLeadOfABlockedJoint)
{
    // The joints did not follow their last references: those stay a lead off, not further.
    const std::array<double, 2> target{1.0, -1.0};
    const std::array<double, 2> reference{0.2, -0.2};
    const std::array<double, 2> measured{0.0, 0.0};
    const auto next = stepReference(target, reference, measured, 0.5, 0.1);
    ASSERT_EQ(next.size(), 2U);
    EXPECT_NEAR(next[0], 0.1, 1e-12);
    EXPECT_NEAR(next[1], -0.1, 1e-12);
}

TEST(BridgeProtocol, CountsTurnsAcrossTheHalfTurnFromWrappedReadings)
{
    const double pi = std::numbers::pi;
    // Read within one turn: -3.1 then 3.1 is 0.083 rad further on, past -pi.
    EXPECT_NEAR(countTurns(-3.1, -3.1, 3.1), -3.1 - (2.0 * pi - 6.2), 1e-12);
    // And back the other way, several turns out.
    EXPECT_NEAR(countTurns(-9.4, 3.1, -3.1), -9.4 + (2.0 * pi - 6.2), 1e-12);
}

TEST(BridgeProtocol, KeepsCountedReadingsAsTheyAre)
{
    EXPECT_NEAR(countTurns(-3.15, -3.15, -3.2), -3.2, 1e-12);
    EXPECT_NEAR(countTurns(9.7, 9.7, 9.75), 9.75, 1e-12);
}

TEST(BridgeProtocol, TurnsTheLongWayToATargetTurnsAway)
{
    // A screw three turns on: the reference heads there, not to the nearest equal angle.
    const std::array<double, 1> target{-3.0 * 2.0 * std::numbers::pi};
    const std::array<double, 1> at{-0.1};
    const auto next = stepReference(target, at, at, 0.01, 0.1);
    ASSERT_EQ(next.size(), 1U);
    EXPECT_NEAR(next[0], -0.11, 1e-12);
}

// A wrench of the force along z and the torque about z off a load the tool held at the start.
std::array<double, 6> pressing(double force_z_n, double torque_z_nm = 0.0)
{
    return {1.0, 2.0, -5.0 + force_z_n, 0.1, 0.2, 0.3 + torque_z_nm};
}

TEST(ForceGuard, TaresOnItsFirstWrenchAndTripsOnceOverForTheHold)
{
    ForceGuard guard(10.0, 0.0, 0.0, 0.1);
    EXPECT_TRUE(guard.update(pressing(0.0), 0.0).empty());
    EXPECT_TRUE(guard.update(pressing(20.0), 0.01).empty());  // over, not yet held
    EXPECT_TRUE(guard.update(pressing(20.0), 0.06).empty());
    EXPECT_FALSE(guard.update(pressing(20.0), 0.12).empty());  // 0.11 s over
}

TEST(ForceGuard, ForgivesBriefExcursions)
{
    ForceGuard guard(10.0, 0.0, 0.0, 0.1);
    static_cast<void>(guard.update(pressing(0.0), 0.0));
    EXPECT_TRUE(guard.update(pressing(20.0), 0.01).empty());
    EXPECT_TRUE(guard.update(pressing(5.0), 0.05).empty());  // under again: the hold restarts
    EXPECT_TRUE(guard.update(pressing(20.0), 0.08).empty());
    EXPECT_TRUE(guard.update(pressing(20.0), 0.15).empty());  // 0.07 s over
}

TEST(ForceGuard, FiltersOutASingleSpike)
{
    // At 5 Hz a 4 ms sample moves the estimate a ninth of the way: a 50 N spike reads some 6 N.
    ForceGuard guard(10.0, 0.0, 5.0, 0.0);
    static_cast<void>(guard.update(pressing(0.0), 0.0));
    EXPECT_TRUE(guard.update(pressing(50.0), 0.004).empty());
    EXPECT_NEAR(guard.peakForceN(), 50.0 * 0.004 / (0.004 + 1.0 / (10.0 * std::numbers::pi)), 1e-9);
    EXPECT_TRUE(guard.update(pressing(0.0), 0.008).empty());
}

TEST(ForceGuard, ChecksTheTorqueToo)
{
    ForceGuard guard(0.0, 1.0, 0.0, 0.0);
    static_cast<void>(guard.update(pressing(0.0), 0.0));
    EXPECT_TRUE(guard.update(pressing(100.0, 0.5), 0.01).empty());  // the force check is off
    EXPECT_FALSE(guard.update(pressing(0.0, 1.5), 0.02).empty());
}

TEST(ForceGuard, ResetTakesANewTareAndClearsThePeaks)
{
    ForceGuard guard(10.0, 0.0, 0.0, 0.0);
    static_cast<void>(guard.update(pressing(0.0), 0.0));
    static_cast<void>(guard.update(pressing(7.0), 0.01));
    EXPECT_NEAR(guard.peakForceN(), 7.0, 1e-9);
    guard.reset();
    EXPECT_EQ(guard.peakForceN(), 0.0);
    static_cast<void>(guard.update(pressing(30.0), 0.02));  // the new tare
    EXPECT_TRUE(guard.update(pressing(35.0), 0.03).empty());
    EXPECT_NEAR(guard.peakForceN(), 5.0, 1e-9);
}

}  // namespace
