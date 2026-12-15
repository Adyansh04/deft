#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <limits>
#include <new>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include "deft_controllers/guarded_motion.hpp"
#include "deft_estimation/wrench_estimator.hpp"

// Counts heap allocations while `counting` is set, so a test can show that the real-time calls
// allocate nothing.
namespace
{
std::atomic<bool> counting{false};
std::atomic<int> allocations{0};

void * allocate(std::size_t size)
{
    if (counting.load())
    {
        allocations.fetch_add(1);
    }
    if (void * memory = std::malloc(size == 0 ? 1 : size))
    {
        return memory;
    }
    throw std::bad_alloc();
}
}  // namespace

void * operator new(std::size_t size)
{
    return allocate(size);
}

void * operator new[](std::size_t size)
{
    return allocate(size);
}

void operator delete(void * memory) noexcept
{
    std::free(memory);
}

void operator delete[](void * memory) noexcept
{
    std::free(memory);
}

void operator delete(void * memory, std::size_t) noexcept
{
    std::free(memory);
}

void operator delete[](void * memory, std::size_t) noexcept
{
    std::free(memory);
}

namespace
{

using deft_controllers::GuardCondition;
using deft_controllers::GuardedMotion;
using deft_controllers::GuardedMotionLimits;
using deft_controllers::GuardedOutcome;
using deft_controllers::GuardedResult;
using deft_controllers::GuardSignal;
using deft_controllers::ScrewGoal;
using Wrench = deft_estimation::WrenchEstimator::Wrench;

std::string inertial(double mass_kg, double com_z_m)
{
    return "<inertial><origin xyz=\"0 0 " + std::to_string(com_z_m) + "\"/><mass value=\"" +
           std::to_string(mass_kg) +
           "\"/><inertia ixx=\"1e-3\" ixy=\"0\" ixz=\"0\" iyy=\"1e-3\" iyz=\"0\" izz=\"1e-3\"/>"
           "</inertial>";
}

std::string joint(
    const std::string & name,
    const std::string & parent,
    const std::string & child,
    double z_m,
    const char * axis,
    double limit_rad,
    const char * type = "revolute")
{
    return "<joint name=\"" + name + "\" type=\"" + type + "\"><parent link=\"" + parent
           + "\"/><child link=\"" + child + "\"/><origin xyz=\"0 0 " + std::to_string(z_m)
           + "\"/><axis xyz=\"" + axis + "\"/><limit lower=\"" + std::to_string(-limit_rad)
           + "\" upper=\"" + std::to_string(limit_rad)
           + "\" effort=\"50\" velocity=\"2\"/></joint>";
}

// An elbow arm with a wrist, its links carrying mass so the gravity model matters; `redundant`
// adds a joint about the upper arm's axis, as a 7-DoF arm has; `continuous_wrist` makes the last
// joint turn without limit.
std::string arm(bool redundant = false, double base_limit_rad = 3.0, bool continuous_wrist = false)
{
    std::string urdf = "<robot name=\"arm\"><link name=\"base\"/>";
    const std::vector<std::pair<std::string, std::string>> links =
        redundant
            ? std::vector<std::pair<
                  std::string,
                  std::
                      string>>{{"l1", inertial(1.0, 0.05)}, {"l2", inertial(1.0, 0.07)}, {"l2b", inertial(0.5, 0.07)}, {"l3", inertial(1.0, 0.15)}, {"l4", inertial(0.5, 0.02)}, {"l5", inertial(0.5, 0.02)}, {"l6", inertial(0.3, 0.02)}}
            : std::vector<std::pair<std::string, std::string>>{
                  {"l1", inertial(1.0, 0.05)},
                  {"l2", inertial(1.0, 0.15)},
                  {"l3", inertial(1.0, 0.15)},
                  {"l4", inertial(0.5, 0.02)},
                  {"l5", inertial(0.5, 0.02)},
                  {"l6", inertial(0.3, 0.02)}};
    for (const auto & [name, body] : links)
    {
        urdf += "<link name=\"" + name + "\">" + body + "</link>";
    }
    urdf += "<link name=\"tool\"/>";
    urdf += joint("j1", "base", "l1", 0.1, "0 0 1", base_limit_rad);
    urdf += joint("j2", "l1", "l2", 0.1, "0 1 0", 3.0);
    if (redundant)
    {
        urdf += joint("j2b", "l2", "l2b", 0.15, "0 0 1", 3.0);
        urdf += joint("j3", "l2b", "l3", 0.15, "0 1 0", 3.0);
    }
    else
    {
        urdf += joint("j3", "l2", "l3", 0.3, "0 1 0", 3.0);
    }
    urdf += joint("j4", "l3", "l4", 0.3, "0 0 1", 3.0);
    urdf += joint("j5", "l4", "l5", 0.05, "0 1 0", 3.0);
    urdf +=
        joint("j6", "l5", "l6", 0.05, "0 0 1", 3.0, continuous_wrist ? "continuous" : "revolute");
    urdf +=
        "<joint name=\"tip\" type=\"fixed\"><parent link=\"l6\"/><child link=\"tool\"/>"
        "<origin xyz=\"0 0 0.1\"/></joint></robot>";
    return urdf;
}

const std::vector<double> kStart6{0.1, 0.6, 1.2, 0.1, 0.8, 0.0};
const std::vector<double> kStart7{0.1, 0.6, 0.2, 1.2, 0.1, 0.8, 0.0};
const Eigen::Vector3d kDown(0.0, 0.0, -1.0);

GuardedMotionLimits limits()
{
    GuardedMotionLimits out;
    out.cycle_s = 0.002;
    out.default_speed_m_s = 0.01;
    out.max_speed_m_s = 0.05;
    out.max_acceleration_m_s2 = 0.5;
    out.max_jerk_m_s3 = 10.0;
    out.max_joint_velocity_rad_s = 1.0;
    out.tare_s = 0.02;
    out.min_elapsed_s = 0.05;
    out.filter_cutoff_hz = 50.0;
    out.debounce_cycles = 2;
    return out;
}

// Plays the arm: it follows each command exactly, and its joints report gravity plus the torque
// of the force the tool exerts, from `pushing` (base frame, N) at the tool's position, or of the
// wrench, from `wrenching` (N, then N m). `count` counts the motion's allocations.
struct Rig
{
    explicit Rig(
        const std::string & urdf,
        std::vector<double> start,
        const GuardedMotionLimits & tuning = limits())
        : motion(urdf, "base", "tool", tuning)
        , model(*deft_estimation::WrenchEstimator::fromUrdf(urdf, "base", "tool"))
        , q(std::move(start))
        , tau(q.size(), 0.0)
        , q_kdl(static_cast<unsigned int>(q.size()))
        , jac(static_cast<unsigned int>(q.size()))
    {
        KDL::Tree tree;
        kdl_parser::treeFromString(urdf, tree);
        tree.getChain("base", "tool", chain);
        fk.emplace(chain);
        jacobian.emplace(chain);
        motion.hold(q);
    }

    KDL::Frame tool()
    {
        for (std::size_t i = 0; i < q.size(); ++i)
        {
            q_kdl(static_cast<unsigned int>(i)) = q[i];
        }
        KDL::Frame out;
        fk->JntToCart(q_kdl, out);
        return out;
    }

    void step()
    {
        const KDL::Frame now = tool();
        jacobian->JntToJac(q_kdl, jac);
        Wrench exerted = Wrench::Zero();
        if (wrenching)
        {
            exerted = wrenching(now);
        }
        else if (pushing)
        {
            exerted.head<3>() = pushing(now);
        }
        const auto gravity = model.gravityTorque(q);
        for (std::size_t i = 0; i < q.size(); ++i)
        {
            const auto col = static_cast<Eigen::Index>(i);
            tau[i] = gravity(col) + bias_nm[i] + jac.data.col(col).dot(exerted);
        }
        std::vector<double> reported = q;
        if (wrapped_joint)
        {
            reported[*wrapped_joint] = std::remainder(q[*wrapped_joint], 2.0 * std::numbers::pi);
        }
        counting = count;
        const auto command = motion.step(reported, tau);
        counting = false;
        q.assign(command.begin(), command.end());
    }

    std::optional<GuardedResult> run(int max_steps = 20000)
    {
        for (int i = 0; i < max_steps; ++i)
        {
            step();
            counting = count;
            auto result = motion.takeResult();
            counting = false;
            if (result)
            {
                return result;
            }
        }
        return std::nullopt;
    }

    GuardedMotion motion;
    deft_estimation::WrenchEstimator model;
    std::vector<double> q;
    std::vector<double> tau;
    std::array<double, 8> bias_nm{};
    // A joint read within one turn, as a continuous joint's encoder reads.
    std::optional<std::size_t> wrapped_joint;
    std::function<Eigen::Vector3d(const KDL::Frame &)> pushing;
    std::function<Wrench(const KDL::Frame &)> wrenching;
    bool count{false};
    KDL::Chain chain;
    std::optional<KDL::ChainFkSolverPos_recursive> fk;
    std::optional<KDL::ChainJntToJacSolver> jacobian;
    KDL::JntArray q_kdl;
    KDL::Jacobian jac;
};

Eigen::Vector3d position(const KDL::Frame & frame)
{
    return {frame.p.x(), frame.p.y(), frame.p.z()};
}

// A stiff wall across the line `depth_m` ahead of `from`: the tool presses into it along `along`.
std::function<Eigen::Vector3d(const KDL::Frame &)> wall(
    const Eigen::Vector3d & from, const Eigen::Vector3d & along, double depth_m, double n_per_m)
{
    return [=](const KDL::Frame & tool) {
        const double inside = (position(tool) - from).dot(along) - depth_m;
        return Eigen::Vector3d(along * n_per_m * std::max(0.0, inside));
    };
}

// A thread on a post along `axis` (the way the part advances) through `centre`, level with the
// tool's start; the tool holds the part. The contact is springs: the part lands on the thread's
// helix (how deep depends on its turn), follows it as it turns, drops a pitch when turned back
// past the thread's start (at `start_rad` of the part's turn), and stops on a shoulder at
// `seat_m`, where turning on clamps it so the torque about the axis climbs steeply. Near the
// thread its flanks push the part towards the axis. Without `threaded` it is a flat face.
struct Thread
{
    Wrench operator()(const KDL::Frame & tool)
    {
        constexpr double kTwoPi = 2.0 * std::numbers::pi;
        double turning_rad = 0.0;
        if (last)
        {
            const KDL::Vector spin = (tool.M * last->Inverse()).GetRot();
            turning_rad = Eigen::Vector3d(spin.x(), spin.y(), spin.z()).dot(axis);
            turn_rad += turning_rad;
        }
        last = tool.M;
        const KDL::Vector at = tool * KDL::Vector(in_tool.x(), in_tool.y(), in_tool.z());
        const Eigen::Vector3d part(at.x(), at.y(), at.z());
        const Eigen::Vector3d from_centre = part - centre;
        const double depth_m = from_centre.dot(axis);
        const Eigen::Vector3d off_axis = from_centre - axis * depth_m;

        double support_m = touch_m;
        double clamp_n = 0.0;
        if (threaded)
        {
            const double turns = (turn_rad - start_rad) / kTwoPi;
            if (!landed)
            {
                lane = static_cast<int>(std::floor(turns));
            }
            double helix_m = touch_m + pitch_m * (turns - lane);
            if (helix_m < touch_m)
            {
                --lane;
                helix_m += pitch_m;
            }
            if (helix_m >= seat_m)
            {
                seat_from_m = std::min(seat_from_m, helix_m);
                clamp_n = clamp_n_m * (helix_m - seat_from_m);
            }
            else
            {
                seat_from_m = std::numeric_limits<double>::infinity();
            }
            support_m = std::min(helix_m, seat_m);
        }
        const double pressing_n = stiffness_n_m * std::max(0.0, depth_m - support_m);
        landed = landed || pressing_n > 0.0;
        const double sliding = static_cast<double>((turning_rad > 0.0) - (turning_rad < 0.0));
        double torque_nm =
            friction_m * pressing_n * sliding + clamp_n * (friction_m + pitch_m / kTwoPi);
        if (threaded && support_m < seat_m)
        {
            // The helix under the part turns it the screw way; the arm holds against it.
            torque_nm -= pressing_n * pitch_m / kTwoPi;
        }
        Wrench out = Wrench::Zero();
        out.head<3>() = axis * pressing_n;
        if (threaded && depth_m > touch_m - 0.002)
        {
            out.head<3>() += centring_n_m * off_axis;
        }
        // The wrench at the tool's origin: the force acts at the part.
        out.tail<3>() = (axis * torque_nm) + (part - position(tool)).cross(out.head<3>());
        return out;
    }

    Eigen::Vector3d axis;
    Eigen::Vector3d centre;
    double touch_m{0.003};
    double pitch_m{0.004};
    double start_rad{-1.0};
    double seat_m{0.017};
    bool threaded{true};
    double stiffness_n_m{20000.0};
    double centring_n_m{3000.0};
    double clamp_n_m{1.0e6};
    // Friction's lever: its coefficient times the thread's mean radius, m.
    double friction_m{0.005};
    double turn_rad{0.0};
    int lane{0};
    bool landed{false};
    double seat_from_m{std::numeric_limits<double>::infinity()};
    std::optional<KDL::Rotation> last;
    // Where the part's centre sits in the tool's frame, m.
    Eigen::Vector3d in_tool{Eigen::Vector3d::Zero()};
};

// A right-handed thread of 4 mm pitch along `axis`, the part turning about `point`, at 0.8 rad/s.
ScrewGoal screwAlong(const Eigen::Vector3d & axis, const Eigen::Vector3d & point)
{
    ScrewGoal goal;
    goal.axis = axis;
    goal.point = point;
    goal.pitch_m = 0.004;
    goal.max_turns = 4.0;
    goal.turn_rate_rad_s = 0.8;
    return goal;
}

Eigen::Vector3d toolAxis(const KDL::Frame & tool)
{
    const KDL::Vector z = tool.M.UnitZ();
    return {z.x(), z.y(), z.z()};
}

const std::array<GuardCondition, 1> kPushAbove5N{
    GuardCondition{.signal = GuardSignal::kForceAgainstMotion, .below = false, .threshold = 5.0}};

TEST(GuardedMotion, MovesAlongTheLineAndHolds)
{
    Rig rig(arm(), kStart6);
    const KDL::Frame before = rig.tool();
    ASSERT_FALSE(rig.motion.start(kDown, 0.02, 0.01, {}, false).has_value());
    EXPECT_TRUE(rig.motion.busy());

    double fastest_m_s = 0.0;
    Eigen::Vector3d last = position(before);
    std::optional<GuardedResult> result;
    for (int i = 0; i < 20000 && !result; ++i)
    {
        rig.step();
        const Eigen::Vector3d now = position(rig.tool());
        fastest_m_s = std::max(fastest_m_s, (now - last).norm() / 0.002);
        last = now;
        result = rig.motion.takeResult();
    }
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kReached);
    EXPECT_EQ(result->condition, -1);
    EXPECT_NEAR(result->travelled_m, 0.02, 1e-9);
    EXPECT_FALSE(rig.motion.busy());

    const KDL::Frame after = rig.tool();
    const Eigen::Vector3d moved = position(after) - position(before);
    EXPECT_NEAR(moved.dot(kDown), 0.02, 2e-4);                        // m along the line
    EXPECT_LT((moved - kDown * moved.dot(kDown)).norm(), 2e-4);       // m off it
    EXPECT_LT((before.M.Inverse() * after.M).GetRot().Norm(), 2e-3);  // rad of turn
    EXPECT_LT(fastest_m_s, 0.0105);

    // Held: more steps change nothing.
    const std::vector<double> held = rig.q;
    for (int i = 0; i < 100; ++i)
    {
        rig.step();
    }
    EXPECT_EQ(rig.q, held);
}

TEST(GuardedMotion, StopsSoonAfterTheForceCrossesTheThreshold)
{
    Rig rig(arm(), kStart6);
    const Eigen::Vector3d from = position(rig.tool());
    // 5000 N/m: the force reaches 5 N one millimetre into the wall, 10 mm down the line.
    rig.pushing = wall(from, kDown, 0.01, 5000.0);
    ASSERT_FALSE(rig.motion.start(kDown, 0.05, 0.01, kPushAbove5N, false).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStopped);
    EXPECT_EQ(result->condition, 0);
    // It came to rest within a millimetre past the crossing, at 10 mm/s under the caps.
    EXPECT_GT(result->travelled_m, 0.011);
    EXPECT_LT(result->travelled_m, 0.012);
    EXPECT_GT(result->wrench.head<3>().dot(kDown), 5.0);
}

TEST(GuardedMotion, CompliantLineCentresInAFitOffTheLine)
{
    // A fit on the line for its first 3 mm and 1 mm off it beyond, holding the part on a 5000 N/m
    // spring: the tool pushes against it in proportion to how far off its axis it is. The tare,
    // taken on the line, sees none of it.
    const Eigen::Vector3d across(1.0, 0.0, 0.0);
    const auto fit = [across](const Eigen::Vector3d & from) {
        return [from, across](const KDL::Frame & tool) {
            const Eigen::Vector3d at = position(tool) - from;
            Eigen::Vector3d off = at;
            if (at.dot(kDown) > 0.003)
            {
                off -= 0.001 * across;
            }
            return Eigen::Vector3d(5000.0 * (off - (kDown * off.dot(kDown))));
        };
    };
    for (const bool compliant : {false, true})
    {
        Rig rig(arm(), kStart6);
        const Eigen::Vector3d from = position(rig.tool());
        rig.pushing = fit(from);
        ASSERT_FALSE(rig.motion.start(kDown, 0.01, 0.01, {}, false, compliant).has_value());
        const auto result = rig.run();
        ASSERT_TRUE(result.has_value());
        EXPECT_EQ(result->outcome, GuardedOutcome::kReached);
        const Eigen::Vector3d moved = position(rig.tool()) - from;
        EXPECT_NEAR(moved.dot(kDown), 0.01, 2e-4);  // m along the line
        // Stiff, the tool keeps to the line; compliant, it settles where the fit's spring and its
        // own (screw_lateral_stiffness_n_m, 500 N/m) balance: 5000 / 5500 of the way.
        EXPECT_NEAR(moved.dot(across), compliant ? 0.001 * 5000.0 / 5500.0 : 0.0, 1e-4);
    }
}

TEST(GuardedMotion, TareRemovesATorqueBias)
{
    Rig rig(arm(), kStart6);
    // 5 N m on the shoulder: without the tare it alone reads as more than 3 N at the tool.
    rig.bias_nm[1] = 5.0;
    std::vector<double> biased(rig.model.joints());
    const auto gravity = rig.model.gravityTorque(rig.q);
    for (std::size_t i = 0; i < biased.size(); ++i)
    {
        biased[i] = gravity(static_cast<Eigen::Index>(i)) + rig.bias_nm[i];
    }
    ASSERT_GT(rig.model.wrench(rig.q, biased).head<3>().norm(), 3.0);
    const std::array<GuardCondition, 1> any_force{
        GuardCondition{.signal = GuardSignal::kForceNorm, .below = false, .threshold = 3.0}};
    ASSERT_FALSE(rig.motion.start(kDown, 0.01, 0.01, any_force, false).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kReached);
}

TEST(GuardedMotion, KeepsTheTareToStopWhenContactIsLost)
{
    Rig rig(arm(), kStart6);
    const Eigen::Vector3d from = position(rig.tool());
    rig.pushing = wall(from, kDown, 0.005, 5000.0);
    // No earlier bias: keep_tare is refused.
    EXPECT_TRUE(rig.motion.start(kDown, 0.05, 0.01, kPushAbove5N, true).has_value());
    ASSERT_FALSE(rig.motion.start(kDown, 0.05, 0.01, kPushAbove5N, false).has_value());
    ASSERT_EQ(rig.run()->outcome, GuardedOutcome::kStopped);

    // Back off on the same bias until the force is gone.
    const std::array<GuardCondition, 1> released{
        GuardCondition{.signal = GuardSignal::kForceNorm, .below = true, .threshold = 1.0}};
    ASSERT_FALSE(rig.motion.start(-kDown, 0.05, 0.01, released, true).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStopped);
    EXPECT_LT(result->travelled_m, 0.003);
}

TEST(GuardedMotion, CancelBringsTheToolToRest)
{
    Rig rig(arm(), kStart6);
    ASSERT_FALSE(rig.motion.start(kDown, 0.05, 0.01, {}, false).has_value());
    for (int i = 0; i < 300; ++i)
    {
        rig.step();
    }
    rig.motion.cancel();
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kCanceled);
    EXPECT_GT(result->travelled_m, 0.0);
    EXPECT_LT(result->travelled_m, 0.01);
}

TEST(GuardedMotion, FaultsOnABadReadingAndHolds)
{
    Rig rig(arm(), kStart6);
    ASSERT_FALSE(rig.motion.start(kDown, 0.05, 0.01, {}, false).has_value());
    for (int i = 0; i < 100; ++i)
    {
        rig.step();
    }
    const std::vector<double> before = rig.q;
    std::vector<double> torques = rig.tau;
    torques[2] = std::nan("");
    const auto command = rig.motion.step(rig.q, torques);
    EXPECT_EQ(std::vector<double>(command.begin(), command.end()), before);
    const auto result = rig.motion.takeResult();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kFaulted);
    EXPECT_FALSE(rig.motion.busy());
}

TEST(GuardedMotion, FaultsWhenTheArmDoesNotFollow)
{
    auto tuning = limits();
    tuning.max_tracking_error_rad = 0.002;
    GuardedMotion motion(arm(), "base", "tool", tuning);
    motion.hold(kStart6);
    ASSERT_FALSE(motion.start(kDown, 0.05, 0.01, {}, false).has_value());
    const std::vector<double> torques(6, 0.0);
    std::optional<GuardedResult> result;
    for (int i = 0; i < 5000 && !result; ++i)
    {
        (void)motion.step(kStart6, torques);  // the arm stays put
        result = motion.takeResult();
    }
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kFaulted);
}

TEST(GuardedMotion, FollowsAContinuousJointReadWithinOneTurn)
{
    std::vector<double> start = kStart6;
    start[5] = 3.2;  // past pi: it reads 3.2 - 2 pi
    Rig rig(arm(false, 3.0, true), start);
    rig.wrapped_joint = 5;
    ASSERT_FALSE(rig.motion.start(kDown, 0.02, 0.01, {}, false).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kReached);
    EXPECT_NEAR(rig.q[5], 3.2, 0.01);
}

TEST(GuardedMotion, HoldsAContinuousJointOnItsReadingsTurn)
{
    GuardedMotion motion(arm(false, 3.0, true), "base", "tool", limits());
    std::vector<double> commanded = kStart6;
    commanded[5] = 1.5 - 2.0 * std::numbers::pi;  // the last controller's command, a turn down
    std::vector<double> read = kStart6;
    read[5] = 1.5;
    motion.hold(commanded, read);
    const auto command = motion.step(read, std::vector<double>(6, 0.0));
    EXPECT_NEAR(command[5], 1.5, 1e-9);
}

TEST(GuardedMotion, FaultsBeforeAJointLeavesItsLimits)
{
    // The base joint may turn 0.15 rad from 0.1: a sideways move needs more.
    Rig rig(arm(false, 0.15), kStart6);
    ASSERT_FALSE(rig.motion.start({0.0, 1.0, 0.0}, 0.2, 0.05, {}, false).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kFaulted);
    EXPECT_LE(rig.q[0], 0.15 - 0.02 + 1e-9);
    EXPECT_GE(rig.q[0], -0.15 + 0.02 - 1e-9);
}

TEST(GuardedMotion, RefusesBadGoals)
{
    Rig rig(arm(), kStart6);
    EXPECT_TRUE(rig.motion.start(Eigen::Vector3d::Zero(), 0.01, 0.0, {}, false).has_value());
    EXPECT_TRUE(rig.motion.start(kDown, -0.01, 0.0, {}, false).has_value());
    EXPECT_TRUE(rig.motion.start(kDown, 0.01, std::nan(""), {}, false).has_value());
    const std::vector<GuardCondition> many(9, kPushAbove5N[0]);
    EXPECT_TRUE(rig.motion.start(kDown, 0.01, 0.0, many, false).has_value());
    ASSERT_FALSE(rig.motion.start(kDown, 0.01, 0.0, {}, false).has_value());
    EXPECT_TRUE(rig.motion.start(kDown, 0.01, 0.0, {}, false).has_value());  // busy
}

TEST(GuardedMotion, RedundantArmFollowsTheLineNearItsStart)
{
    Rig rig(arm(true), kStart7);
    const KDL::Frame before = rig.tool();
    ASSERT_FALSE(rig.motion.start(kDown, 0.03, 0.02, {}, false).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kReached);
    const Eigen::Vector3d moved = position(rig.tool()) - position(before);
    EXPECT_NEAR(moved.dot(kDown), 0.03, 3e-4);
    EXPECT_LT(std::abs(rig.q[2] - kStart7[2]), 0.05);  // rad: the spare joint stays near
}

TEST(GuardedMotion, RealTimeCallsAllocateNothing)
{
    Rig rig(arm(true), kStart7);
    const Eigen::Vector3d from = position(rig.tool());
    rig.pushing = wall(from, kDown, 0.005, 5000.0);
    std::vector<double> command(rig.q.size());

    // The counter sees an allocation made while it counts.
    counting = true;
    allocations = 0;
    std::vector<double> probe(64, 1.0);
    counting = false;
    volatile double read = probe.back();
    (void)read;
    ASSERT_GT(allocations.load(), 0);

    counting = true;
    allocations = 0;
    const bool refused = rig.motion.start(kDown, 0.05, 0.01, kPushAbove5N, false).has_value();
    counting = false;
    ASSERT_FALSE(refused);
    std::optional<GuardedResult> result;
    for (int i = 0; i < 20000 && !result; ++i)
    {
        // Only the motion's own calls are counted, not the rig playing the arm.
        const KDL::Frame now = rig.tool();
        rig.jacobian->JntToJac(rig.q_kdl, rig.jac);
        const Eigen::Vector3d force = rig.pushing(now);
        const auto gravity = rig.model.gravityTorque(rig.q);
        for (std::size_t j = 0; j < rig.q.size(); ++j)
        {
            const auto col = static_cast<Eigen::Index>(j);
            rig.tau[j] = gravity(col) + rig.jac.data.col(col).head<3>().dot(force);
        }
        counting = true;
        const auto out = rig.motion.step(rig.q, rig.tau);
        std::copy(out.begin(), out.end(), command.begin());
        result = rig.motion.takeResult();
        counting = false;
        std::copy(command.begin(), command.end(), rig.q.begin());
    }
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStopped);
    EXPECT_EQ(allocations.load(), 0);
}

TEST(GuardedMotion, ScrewFindsTheStartRunsDownAndSeats)
{
    Rig rig(arm(true, 3.0, true), kStart7);
    rig.wrapped_joint = 6;
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    // The part sits 1.5 mm off the tool's axis in the fingers, and the post's axis misses the
    // part's by a millimetre.
    auto thread = std::make_shared<Thread>();
    thread->in_tool = Eigen::Vector3d(0.0015, 0.0, 0.0);
    const KDL::Vector at = before * KDL::Vector(0.0015, 0.0, 0.0);
    const Eigen::Vector3d part(at.x(), at.y(), at.z());
    thread->axis = axis;
    thread->centre = part + (axis.unitOrthogonal() * 0.001);
    rig.wrenching = [thread](const KDL::Frame & tool) {
        return (*thread)(tool);
    };

    rig.count = true;
    allocations = 0;
    counting = true;
    const bool refused = rig.motion.startScrew(screwAlong(axis, part)).has_value();
    counting = false;
    ASSERT_FALSE(refused);
    bool dropped_back = false;
    for (int i = 0; i < 40000 && rig.motion.busy(); ++i)
    {
        rig.step();
        // Its start was found turning back, before it ran down.
        dropped_back = dropped_back || thread->lane < 0;
    }
    const auto result = rig.motion.takeResult();
    rig.count = false;
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kSeated) << result->message;
    EXPECT_EQ(allocations.load(), 0);
    EXPECT_TRUE(dropped_back);
    EXPECT_NEAR(result->travelled_m, thread->seat_m, 5e-4);  // m: on the shoulder
    EXPECT_GT(result->turned_rad, 2.0 * 2.0 * std::numbers::pi);
    EXPECT_GT(result->wrench.tail<3>().dot(axis), 0.3);  // N m: it stopped on the torque

    const KDL::Vector part_now = rig.tool() * KDL::Vector(0.0015, 0.0, 0.0);
    const Eigen::Vector3d off_axis =
        Eigen::Vector3d(part_now.x(), part_now.y(), part_now.z()) - thread->centre;
    EXPECT_LT((off_axis - axis * off_axis.dot(axis)).norm(), 3e-4);  // m: the thread centred it
    // The tool kept its tilt, turned about the axis; the spare joint stayed where it was.
    const KDL::Vector z = rig.tool().M.UnitZ();
    EXPECT_GT(Eigen::Vector3d(z.x(), z.y(), z.z()).dot(axis), 1.0 - 1e-5);
    EXPECT_LT(std::abs(rig.q[2] - kStart7[2]), 0.05);
}

TEST(GuardedMotion, ScrewBacksOffAJamAndEndsStuck)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    auto thread = std::make_shared<Thread>();
    thread->axis = axis;
    thread->centre = position(before);
    thread->seat_m = thread->touch_m + 0.002;  // a burr 2 mm into the thread
    double most_torque_nm = 0.0;
    rig.wrenching = [thread, &most_torque_nm, axis](const KDL::Frame & tool) {
        const Wrench out = (*thread)(tool);
        most_torque_nm = std::max(most_torque_nm, out.tail<3>().dot(axis));
        return out;
    };
    ASSERT_FALSE(rig.motion.startScrew(screwAlong(axis, position(rig.tool()))).has_value());
    const auto result = rig.run(100000);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStuck) << result->message;
    EXPECT_LT(most_torque_nm, 1.0);  // N m: every jam was let go of soon
}

TEST(GuardedMotion, ScrewOnAFaceWithoutAThreadEndsStuck)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    auto thread = std::make_shared<Thread>();
    thread->axis = axis;
    thread->centre = position(before);
    thread->threaded = false;
    rig.wrenching = [thread](const KDL::Frame & tool) {
        return (*thread)(tool);
    };
    ScrewGoal goal = screwAlong(axis, position(before));
    goal.backspin_rad = 1.0;
    ASSERT_FALSE(rig.motion.startScrew(goal).has_value());
    const auto result = rig.run(100000);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStuck) << result->message;
    EXPECT_LT(result->travelled_m, thread->touch_m + 5e-4);  // m: it never went through
}

TEST(GuardedMotion, ScrewWithNothingToTouchEndsStuckAfterItsApproach)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const Eigen::Vector3d axis = toolAxis(rig.tool());
    ASSERT_FALSE(rig.motion.startScrew(screwAlong(axis, position(rig.tool()))).has_value());
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStuck);
    EXPECT_NEAR(result->travelled_m, limits().screw_approach_m, 1e-4);
    EXPECT_NEAR(result->turned_rad, 0.0, 1e-9);
}

TEST(GuardedMotion, CancelTurnsAScrewToRest)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    auto thread = std::make_shared<Thread>();
    thread->axis = axis;
    thread->centre = position(before);
    rig.wrenching = [thread](const KDL::Frame & tool) {
        return (*thread)(tool);
    };
    ASSERT_FALSE(rig.motion.startScrew(screwAlong(axis, position(rig.tool()))).has_value());
    for (int i = 0; i < 2500; ++i)
    {
        rig.step();
    }
    rig.motion.cancel();
    const double turned_at_cancel_rad = rig.motion.screwProgress().turned_rad;
    const auto result = rig.run();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kCanceled);
    // At 0.8 rad/s it comes to rest under 10 rad/s^2 within 0.04 rad.
    EXPECT_LT(std::abs(result->turned_rad - turned_at_cancel_rad), 0.04);
}

TEST(GuardedMotion, TwistPressesOnTurnsItsAngleAndSeats)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    auto face = std::make_shared<Thread>();
    face->axis = axis;
    face->centre = position(before);
    face->threaded = false;
    rig.wrenching = [face](const KDL::Frame & tool) {
        return (*face)(tool);
    };
    ScrewGoal goal = screwAlong(axis, position(before));
    goal.pitch_m = 0.0;
    goal.max_turns = 0.125;
    ASSERT_FALSE(rig.motion.startScrew(goal).has_value());
    const auto result = rig.run(40000);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kSeated) << result->message;
    EXPECT_NEAR(result->turned_rad, std::numbers::pi / 4.0, 0.005);  // rad: an eighth of a turn
    EXPECT_NEAR(result->travelled_m, face->touch_m, 5e-4);           // m: pressed on the face
}

TEST(GuardedMotion, TwistHeldBackEarlyEndsStuck)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const KDL::Frame before = rig.tool();
    const Eigen::Vector3d axis = toolAxis(before);
    auto face = std::make_shared<Thread>();
    face->axis = axis;
    face->centre = position(before);
    face->threaded = false;
    face->friction_m = 0.2;  // 0.6 N m at 3 N: past the controller's 0.3 N m
    rig.wrenching = [face](const KDL::Frame & tool) {
        return (*face)(tool);
    };
    ScrewGoal goal = screwAlong(axis, position(before));
    goal.pitch_m = 0.0;
    goal.max_turns = 0.125;
    ASSERT_FALSE(rig.motion.startScrew(goal).has_value());
    const auto result = rig.run(40000);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->outcome, GuardedOutcome::kStuck);
    EXPECT_LT(result->turned_rad, 0.9 * std::numbers::pi / 4.0);
}

TEST(GuardedMotion, ScrewRefusesBadGoals)
{
    Rig rig(arm(false, 3.0, true), kStart6);
    const Eigen::Vector3d at = position(rig.tool());
    ScrewGoal goal = screwAlong(kDown, at);
    goal.axis = Eigen::Vector3d::Zero();
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    goal = screwAlong(kDown, at);
    goal.pitch_m = -0.001;
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    goal = screwAlong(kDown, at);
    goal.max_turns = -1.0;
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    goal = screwAlong(kDown, at);
    goal.axial_force_n = -1.0;
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    goal = screwAlong(kDown, at);
    goal.turn_rate_rad_s = std::nan("");
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    goal = screwAlong(kDown, at);
    goal.point.x() = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(rig.motion.startScrew(goal).has_value());
    ASSERT_FALSE(rig.motion.startScrew(screwAlong(kDown, at)).has_value());
    EXPECT_TRUE(rig.motion.startScrew(screwAlong(kDown, at)).has_value());   // busy
    EXPECT_TRUE(rig.motion.start(kDown, 0.01, 0.0, {}, false).has_value());  // busy
}

TEST(GuardedMotion, RejectsABadModelOrTuning)
{
    EXPECT_THROW(GuardedMotion(arm(), "base", "nowhere", limits()), std::invalid_argument);
    auto tuning = limits();
    tuning.max_speed_m_s = 0.0;
    EXPECT_THROW(GuardedMotion(arm(), "base", "tool", tuning), std::invalid_argument);
}

}  // namespace
