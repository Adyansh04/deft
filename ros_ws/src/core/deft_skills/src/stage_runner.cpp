#include "deft_skills/stage_runner.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <exception>
#include <expected>
#include <format>
#include <future>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <zmq.hpp>
#include <zmq_addon.hpp>

#include "deft_skills/arm_motion.hpp"
#include "deft_skills/robot_clock.hpp"
#include "deft_skills/scene_client.hpp"
#include "deft_skills/srdf_states.hpp"
#include "deft_skills/task_stages.hpp"

namespace deft_skills
{
namespace
{

// Both fingers move alike: one finger's opening from closed is half the gap between the pads.
double fingerOpening(const deft_robot::GripperModel & gripper, double joint)
{
    return gripper.opening(joint) / 2.0;
}

double fingerJoint(const deft_robot::GripperModel & gripper, double finger_m)
{
    return gripper.joint(2.0 * finger_m);
}

// The wrist turns at least this far between two regrasps of a screw, radians.
constexpr double kMinTurnRad = 0.1;
// A compliant twist comes in this far short of its seat and presses the part on itself, m.
constexpr double kTwistGapM = 0.003;
// How far along a screw the TCP is probed to learn which way the wrist turns, radians.
constexpr double kProbeTurnRad = 0.2;
// The most moves a guided insert makes to align its part out of contact; each one starts from the
// part as seen and the grasp as held, so a few close in on it.
constexpr int kAlignMoves = 4;
// A part turned off its seat is back at its entry within this turn (a twist's slots over their
// lugs), radians, or this far below where its thread starts (a screw), m.
constexpr double kTurnedOffRad = 0.02;
constexpr double kUnscrewedM = 0.0002;
// A turn off makes up with more moves for the fingers slipping on the part, while each move
// brings the part at least this share of its step nearer its entry; it stops after this many moves
// in a row that do not, or after this many times the moves its turn needs.
constexpr double kTurnOffGain = 0.1;
constexpr int kTurnOffStalls = 2;
constexpr int kTurnOffMovesFactor = 3;
// Closing on a part in a close fit, the fingers push it aside into the fit's wall: the arm takes a
// tare with them open, then, the part in them, moves this far towards its seat, slowly, giving way
// across the axis to the force their closing left (m, m/s), so it centres over the part.
constexpr double kSettleM = 0.0005;
constexpr double kSettleSpeedMS = 0.001;
// The arm is at rest once its TCP moves less than this between readings this far apart (m, rad,
// s), this many readings in a row; it gets this long to come to rest (s).
constexpr double kStillM = 0.00005;
constexpr double kStillRad = 0.0005;
constexpr double kStillPeriodS = 0.05;
constexpr int kStillReadings = 3;
constexpr double kStillTimeoutS = 2.0;
// A part that comes off with the fingers stays within this of how they held it, m.
constexpr double kStayedM = 0.01;

/// The goal's turn of a part's symmetry nearest how the part sits in the goal's frame.
Eigen::Isometry3d goalTurn(const Stage & stage, const Eigen::Isometry3d & in_goal)
{
    Eigen::Isometry3d turn = Eigen::Isometry3d::Identity();
    if (stage.symmetry == 2 && in_goal.linear()(0, 0) < 0.0)
    {
        turn.rotate(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitZ()));
    }
    return turn;
}

/// A turn of a part about its approach axis, in its own frame.
Eigen::Isometry3d turnedAbout(const Stage & stage, double turn_rad)
{
    return Eigen::Isometry3d(Eigen::AngleAxisd(turn_rad, stage.approach_axis));
}

/// A part's pose backed off from its mate along the stage's approach axis.
Eigen::Isometry3d backedOff(const Stage & stage, const Eigen::Isometry3d & pose, double distance_m)
{
    Eigen::Isometry3d out = pose;
    out.translate(distance_m * stage.approach_axis);
    return out;
}

template <typename Service>
std::expected<void, std::string> callService(
    const typename rclcpp::Client<Service>::SharedPtr & client,
    const std::shared_ptr<typename Service::Request> & request,
    std::chrono::milliseconds timeout)
{
    if (!client->wait_for_service(timeout))
    {
        return std::unexpected(
            std::format("{} is not offered: is task_scene running?", client->get_service_name()));
    }
    auto future = client->async_send_request(request);
    if (future.wait_for(timeout) != std::future_status::ready)
    {
        client->remove_pending_request(future);
        return std::unexpected(std::format("{} did not answer", client->get_service_name()));
    }
    const auto response = future.get();
    if (!response->success)
    {
        return std::unexpected(
            std::format("{}: {}", client->get_service_name(), response->message));
    }
    return {};
}

std::expected<void, std::string> stopIf(const StageRunner::Cancelled & cancelled)
{
    if (cancelled())
    {
        return std::unexpected("cancelled");
    }
    return {};
}

/// The poses of a stage's part and mate in MoveIt's scene.
std::expected<std::pair<Eigen::Isometry3d, Eigen::Isometry3d>, std::string> locate(
    const SceneClient & scene, const Stage & stage)
{
    const auto poses = scene.objectPoses({stage.part, stage.mate});
    if (!poses)
    {
        return std::unexpected(poses.error());
    }
    for (const auto & name : {stage.part, stage.mate})
    {
        if (!poses->contains(name))
        {
            return std::unexpected(
                std::format(
                    "MoveIt's scene has no {} in the world: is task_scene running, or is it "
                    "still held?",
                    name));
        }
    }
    return std::pair{poses->at(stage.part), poses->at(stage.mate)};
}

}  // namespace

StageRunner::AllowedContacts::AllowedContacts(StageRunner & runner) : runner_(runner) {}

StageRunner::AllowedContacts::~AllowedContacts()
{
    try
    {
        if (const auto forbidden = runner_.allow(pairs_, false); !forbidden)
        {
            RCLCPP_WARN(
                runner_.logger_,
                "The stage's contacts stay allowed: %s",
                forbidden.error().c_str());
        }
    }
    catch (const std::exception & error)
    {
        RCLCPP_WARN(runner_.logger_, "The stage's contacts stay allowed: %s", error.what());
    }
}

StageRunner::Status StageRunner::AllowedContacts::add(const Pairs & pairs)
{
    auto allowed = runner_.allow(pairs, true);
    if (allowed)
    {
        pairs_.insert(pairs_.end(), pairs.begin(), pairs.end());
    }
    return allowed;
}

StageRunner::Status StageRunner::AllowedContacts::remove(const Pairs & pairs)
{
    auto forbidden = runner_.allow(pairs, false);
    if (forbidden)
    {
        std::erase_if(pairs_, [&pairs](const auto & pair) {
            return std::ranges::find(pairs, pair) != pairs.end();
        });
    }
    return forbidden;
}

StageRunner::StageRunner(
    rclcpp::Node & node,
    const rclcpp::CallbackGroup::SharedPtr & group,
    std::shared_ptr<const SceneClient> scene,
    std::vector<Stage> stages,
    StageSettings settings)
    : scene_(std::move(scene))
    , stages_(std::move(stages))
    , settings_(std::move(settings))
    , logger_(node.get_logger())
    , clock_(node.get_clock())
    , attach_client_(node.create_client<deft_msgs::srv::AttachPart>(
          settings_.scene_node + "/attach", rclcpp::ServicesQoS(), group))
    , allow_client_(node.create_client<deft_msgs::srv::AllowContacts>(
          settings_.scene_node + "/allow_contacts", rclcpp::ServicesQoS(), group))
{}

std::expected<double, std::string> StageRunner::run(
    ArmMotion & motion, const std::string & name, const Phase & phase, const Cancelled & cancelled)
{
    const auto found = std::ranges::find(stages_, name, &Stage::name);
    if (found == stages_.end())
    {
        return std::unexpected(std::format("the task has no stage {}", name));
    }
    const Stage & stage = *found;
    phase("locating");
    const auto located = locate(*scene_, stage);
    if (!located)
    {
        return std::unexpected(located.error());
    }
    const auto & [part, mate] = *located;
    AllowedContacts allowed(*this);
    Pairs touching;
    for (const auto & link : settings_.touch_links)
    {
        touching.emplace_back(link, stage.part);
    }
    // Held, the part still touches what it rests on until it is lifted off it, and so may the
    // fingers round it (a cradle or a pocket's rim).
    Pairs resting;
    if (!stage.support.empty())
    {
        resting.emplace_back(stage.part, stage.support);
        for (const auto & link : settings_.touch_links)
        {
            resting.emplace_back(link, stage.support);
        }
    }
    touching.insert(touching.end(), resting.begin(), resting.end());
    const auto grasp =
        allowed.add(touching)
            .and_then([&] { return pick(motion, stage, part, mate, phase, cancelled); })
            .and_then([&](const Grasp & held) {
                return allowed.remove(resting).transform([&] { return held; });
            })
            .and_then([&](Grasp held) { return inHand(motion, stage, std::move(held)); });
    if (!grasp)
    {
        return std::unexpected(grasp.error());
    }
    if (auto placed = place(motion, stage, mate, *grasp, allowed, phase, cancelled); !placed)
    {
        return std::unexpected(placed.error());
    }
    phase("checking");
    return check(stage);
}

std::expected<double, std::string> StageRunner::takeApart(
    ArmMotion & motion, const std::string & name, const Phase & phase, const Cancelled & cancelled)
{
    const auto found = std::ranges::find(stages_, name, &Stage::name);
    if (found == stages_.end())
    {
        return std::unexpected(std::format("the task has no stage {}", name));
    }
    const Stage & stage = *found;
    if (!stage.start)
    {
        return std::unexpected(
            std::format("the task gives {} no start (scene.start) to take it back to", stage.part));
    }
    phase("locating");
    std::vector<std::string> names{stage.part, stage.mate};
    if (!stage.support.empty() && stage.support != stage.mate)
    {
        names.push_back(stage.support);
    }
    const auto poses = scene_->objectPoses(names);
    if (!poses)
    {
        return std::unexpected(poses.error());
    }
    for (const auto & object : names)
    {
        if (!poses->contains(object))
        {
            return std::unexpected(std::format("MoveIt's scene has no {} in the world", object));
        }
    }
    const Eigen::Isometry3d part = poses->at(stage.part);
    const Eigen::Isometry3d support =
        stage.support.empty() ? Eigen::Isometry3d::Identity() : poses->at(stage.support);
    // Let go a little above where it lay: it settles into its pocket instead of being pressed in.
    Eigen::Isometry3d laid = support * *stage.start;
    laid.translation().z() += settings_.drop_m;
    // Back along the TCP's z, which points into the part.
    const auto above = [this](const Eigen::Isometry3d & tcp) -> Eigen::Isometry3d {
        return tcp * Eigen::Translation3d(0.0, 0.0, -settings_.pregrasp_m);
    };
    std::optional<Grasp> chosen;
    std::string why;
    for (const auto & in_part : stageGrasps(stage))
    {
        auto joints = motion.ik(above(part * in_part));
        if (!joints)
        {
            why = std::format("above {}: {}", stage.part, joints.error());
            continue;
        }
        if (auto over = motion.ik(above(laid * in_part)); !over)
        {
            why = std::format("above its start: {}", over.error());
            continue;
        }
        chosen = Grasp{.in_part = in_part, .pregrasp = std::move(*joints)};
        break;
    }
    if (!chosen)
    {
        return std::unexpected(
            std::format("no grasp of {} reaches it and its start ({})", stage.part, why));
    }
    // Off along the axis its goal puts it on, from the mate as measured: the part's own axis tilts
    // with the part in the fingers, and pulled along it the part catches its mate's edges.
    const Eigen::Vector3d way_off =
        poses->at(stage.mate).linear() * stage.goal.linear() * stage.approach_axis;
    AllowedContacts allowed(*this);
    // Until it is off its mate the part touches what the stage let it touch, and the fingers round
    // it may touch the same (a nut's fingertips on its base). Only the part's own contacts: a pair
    // of two robot links would be forbidden when the stage ends, against the SRDF.
    Pairs held_on = stage.contacts;
    for (const auto & link : settings_.touch_links)
    {
        held_on.emplace_back(link, stage.part);
        for (const auto & other : partContacts(stage))
        {
            held_on.emplace_back(link, other);
        }
    }
    phase("grasping");
    const auto grasp =
        allowed.add(held_on)
            .and_then([&] {
                return motion
                    .gripper(fingerJoint(settings_.gripper, stage.opening_m), settings_.effort)
                    .transform([](double) {});
            })
            .and_then([&] { return motion.toJoints(chosen->pregrasp); })
            .and_then([&] { return stopIf(cancelled); })
            .and_then([&] {
                return motion.linear(part * chosen->in_part, settings_.insert_velocity_scale);
            })
            .and_then([&] { return tareOpen(motion, way_off); })
            .and_then([&] { return close(motion, stage); })
            .and_then([&] { return centreOn(motion, way_off); })
            .and_then([&] { return attach(stage.part, true); })
            .and_then([&] { return inHand(motion, stage, *chosen); });
    if (!grasp)
    {
        return std::unexpected(grasp.error());
    }
    // The stage's motion backwards: a screw or a twist turned off, then back along the approach.
    phase("removing");
    Eigen::Isometry3d held = grasp->in_part;
    if (stage.motion != StageMotion::kInsert)
    {
        auto turned = turnOff(motion, stage, poses->at(stage.mate), held, cancelled);
        if (!turned)
        {
            return std::unexpected(std::format("turning {} off: {}", stage.part, turned.error()));
        }
        held = *turned;
    }
    Pairs resting;
    if (!stage.support.empty())
    {
        resting.emplace_back(stage.part, stage.support);
        for (const auto & link : settings_.touch_links)
        {
            resting.emplace_back(link, stage.support);
        }
    }
    const auto placed =
        stopIf(cancelled)
            .and_then([&]() -> Status {
                // Drawn out as it went on, where the robot has guarded moves: a part that turned on
                // gives way across the axis, as a part the fingers hold off its axis catches its
                // mate's edges pulled stiffly and tilts out of them; an insert keeps to the line.
                if (motion.hasGuardedController())
                {
                    const auto pulled = motion.guarded(
                        way_off,
                        stage.approach_m,
                        settings_.insert_speed_m_s,
                        settings_.pull_force_n,
                        false,
                        stage.motion != StageMotion::kInsert);
                    if (!pulled)
                    {
                        return std::unexpected(pulled.error());
                    }
                    if (pulled->stopped)
                    {
                        return std::unexpected(
                            std::format(
                                "{} held on its mate {:.1f} mm out, against {:.1f} N",
                                stage.part,
                                1000.0 * pulled->travelled_m,
                                pulled->force_n.norm()));
                    }
                    return {};
                }
                Eigen::Isometry3d backed = motion.tcpPose();
                backed.pretranslate(stage.approach_m * way_off);
                return motion.linear(backed, settings_.insert_velocity_scale);
            })
            .and_then([&] {
                phase("lifting");
                Eigen::Isometry3d lifted = motion.tcpPose();
                lifted.translation().z() += settings_.lift_m;
                return motion.linear(lifted);
            })
            .and_then([&]() -> Status {
                // Come off with the fingers, the part is seen where they hold it; held fast on its
                // mate, it stays behind and the fingers slide off it.
                const auto now = inHand(motion, stage, Grasp{.in_part = held});
                if (!now)
                {
                    return std::unexpected(now.error());
                }
                const double moved_m = (now->in_part.translation() - held.translation()).norm();
                if (moved_m > kStayedM)
                {
                    return std::unexpected(
                        std::format(
                            "{} is not in the fingers: {:.0f} mm from where they held it",
                            stage.part,
                            1000.0 * moved_m));
                }
                held = now->in_part;
                return {};
            })
            .and_then([&] { return allowed.remove(held_on); })
            .and_then([&] { return stopIf(cancelled); })
            .and_then([&]() -> Status {
                phase("carrying");
                const auto over = motion.ik(above(laid * held));
                if (!over)
                {
                    return std::unexpected(
                        std::format("above {}'s start: {}", stage.part, over.error()));
                }
                return motion.toJoints(*over);
            })
            .and_then([&] { return allowed.add(resting); })
            .and_then([&] {
                phase("placing");
                return motion.linear(laid * held, settings_.insert_velocity_scale);
            })
            .and_then([&] {
                phase("releasing");
                return motion
                    .gripper(fingerJoint(settings_.gripper, stage.opening_m), settings_.effort)
                    .transform([](double) {});
            })
            .and_then([&] { return attach(stage.part, false); })
            .and_then([&] {
                phase("retreating");
                return motion.linear(above(motion.tcpPose()));
            });
    if (!placed)
    {
        return std::unexpected(placed.error());
    }
    phase("checking");
    sleepFor(clock_, rclcpp::Duration(settings_.settle));
    const auto ended = scene_->objectPoses(names);
    if (!ended)
    {
        return std::unexpected(ended.error());
    }
    if (!ended->contains(stage.part))
    {
        return std::unexpected(std::format("MoveIt's scene has no {} in the world", stage.part));
    }
    const Eigen::Isometry3d start =
        (stage.support.empty() || !ended->contains(stage.support) ? support
                                                                  : ended->at(stage.support))
        * *stage.start;
    const Eigen::Isometry3d & now = ended->at(stage.part);
    const double error_m = (now.translation() - start.translation()).norm();
    const double tilt_rad =
        std::acos(std::clamp(start.linear().col(2).dot(now.linear().col(2)), -1.0, 1.0));
    if (error_m > settings_.start_tolerance_m || tilt_rad > settings_.goal_tolerance_rad)
    {
        return std::unexpected(
            std::format(
                "{} ended {:.1f} mm and tilted {:.0f} degrees from its start",
                stage.part,
                1000.0 * error_m,
                tilt_rad * 180.0 / std::numbers::pi));
    }
    RCLCPP_INFO(
        logger_,
        "Stage %s taken apart: %s %.1f mm from its start",
        stage.name.c_str(),
        stage.part.c_str(),
        1000.0 * error_m);
    return error_m;
}

std::expected<Eigen::Isometry3d, std::string> StageRunner::turnOff(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & mate,
    const Eigen::Isometry3d & in_part,
    const Cancelled & cancelled) const
{
    const Eigen::Isometry3d entry = partOnMate(stage, 1.0);
    const bool screw = stage.motion == StageMotion::kScrew;
    // Off is against the stage's turn.
    const double way = stageTurn(stage) < 0.0 ? 1.0 : -1.0;
    const int most =
        kTurnOffMovesFactor
        * static_cast<int>(std::ceil(std::abs(stageTurn(stage)) / settings_.max_turn_step_rad));
    Eigen::Isometry3d held = in_part;
    double last_left_rad = 0.0;
    double last_step_rad = 0.0;
    int stalls = 0;
    for (int move = 0;; ++move)
    {
        // Where the part is and how the fingers hold it, measured at rest, as they may slip on it:
        // after a move ends the arm's drives still catch up with the controller's last command.
        // It moves held, in the fingers' frame.
        untilStill(motion);
        const auto now = inHand(motion, stage, Grasp{.in_part = held});
        if (!now)
        {
            return std::unexpected(now.error());
        }
        held = now->in_part;
        const Eigen::Isometry3d in_mate = mate.inverse() * motion.tcpPose() * held.inverse();
        // The turn still to go off, radians: a screw's from its height below where its thread
        // starts, a twist's from its turn about the entry's axis (up to the part's symmetry).
        double left_rad = 0.0;
        bool off = false;
        if (screw)
        {
            const double below_m = entry.translation().z() - in_mate.translation().z();
            left_rad = 2.0 * std::numbers::pi * below_m / stage.pitch_m;
            off = below_m <= kUnscrewedM;
        }
        else
        {
            const Eigen::Vector3d x = entry.linear().transpose() * in_mate.linear().col(0);
            left_rad =
                -way
                * std::remainder(std::atan2(x.y(), x.x()), 2.0 * std::numbers::pi / stage.symmetry);
            off = std::abs(left_rad) <= kTurnedOffRad;
        }
        if (off)
        {
            break;
        }
        const bool gained = move == 0
                            || std::abs(last_left_rad) - std::abs(left_rad)
                                   >= kTurnOffGain * std::abs(last_step_rad);
        stalls = gained ? 0 : stalls + 1;
        if (stalls == kTurnOffStalls || move == most)
        {
            return std::unexpected(
                std::format(
                    "{:.0f} degrees short of its entry after {} moves",
                    left_rad * 180.0 / std::numbers::pi,
                    move));
        }
        const double step_rad =
            std::clamp(left_rad, -settings_.max_turn_step_rad, settings_.max_turn_step_rad);
        last_left_rad = left_rad;
        last_step_rad = step_rad;
        if (motion.hasGuardedController())
        {
            // About its own axis as measured, which it sits on, and free across it: a stiff turn
            // tilts a part in its mate's play until it binds, and a turn about its mate's axis
            // levers a part that sits off it. A twist is pressed lightly onto its seat, as it went
            // on; a screw is drawn lightly out, so its thread lifts it. The controller turns by
            // the right-hand rule about the axis it is given.
            const Eigen::Isometry3d part = mate * in_mate;
            const double out = screw ? 1.0 : -1.0;
            const auto turned = stopIf(cancelled).and_then([&] {
                return motion.screw(
                    out * (part.linear() * stage.approach_axis),
                    part.translation(),
                    0.0,
                    std::abs(step_rad) / (2.0 * std::numbers::pi),
                    out * way * step_rad > 0.0,
                    settings_.breakaway_torque_nm);
            });
            if (!turned)
            {
                return std::unexpected(turned.error());
            }
            continue;
        }
        // From where it is seen, turned about its mate's axis through it, the rest of the way or a
        // step, and up its thread: about its own axis, any tilt it has grows with each move.
        const Eigen::Vector3d at = in_mate.translation();
        const double rise_m = screw ? stage.pitch_m * step_rad / (2.0 * std::numbers::pi) : 0.0;
        const Eigen::Isometry3d next = Eigen::Translation3d(at + Eigen::Vector3d(0.0, 0.0, rise_m))
                                       * Eigen::AngleAxisd(way * step_rad, Eigen::Vector3d::UnitZ())
                                       * Eigen::Translation3d(-at) * in_mate;
        if (auto moved = stopIf(cancelled).and_then(
                [&] { return motion.linear(mate * next * held, settings_.turn_velocity_scale); });
            !moved)
        {
            return std::unexpected(moved.error());
        }
    }
    return held;
}

void StageRunner::untilStill(ArmMotion & motion) const
{
    RobotDeadline deadline(clock_, rclcpp::Duration::from_seconds(kStillTimeoutS));
    Eigen::Isometry3d last = motion.tcpPose();
    for (int still = 0; still < kStillReadings && !deadline.passed();)
    {
        sleepFor(clock_, rclcpp::Duration::from_seconds(kStillPeriodS));
        const Eigen::Isometry3d now = motion.tcpPose();
        const Eigen::Isometry3d moved = last.inverse() * now;
        const bool unmoved = moved.translation().norm() < kStillM
                             && Eigen::AngleAxisd(moved.linear()).angle() < kStillRad;
        still = unmoved ? still + 1 : 0;
        last = now;
    }
}

StageRunner::Status StageRunner::tareOpen(ArmMotion & motion, const Eigen::Vector3d & off) const
{
    if (!motion.hasGuardedController())
    {
        return {};
    }
    return motion.guarded(-off, kSettleM, kSettleSpeedMS, settings_.insert_force_n)
        .transform([](const GuardedMove &) {});
}

StageRunner::Status StageRunner::centreOn(ArmMotion & motion, const Eigen::Vector3d & off) const
{
    if (!motion.hasGuardedController())
    {
        return {};
    }
    return motion.guarded(-off, kSettleM, kSettleSpeedMS, settings_.insert_force_n, true, true)
        .transform([](const GuardedMove &) {});
}

std::expected<StageRunner::Grasp, std::string> StageRunner::pick(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & part,
    const Eigen::Isometry3d & mate,
    const Phase & phase,
    const Cancelled & cancelled) const
{
    const auto grasp = chooseGrasp(motion, stage, part, mate);
    if (!grasp)
    {
        return std::unexpected(grasp.error());
    }
    phase("grasping");
    const Eigen::Isometry3d tcp = part * grasp->in_part;
    Eigen::Isometry3d lifted = tcp;
    lifted.translation().z() += settings_.lift_m;
    // Each step runs once the one before it has succeeded.
    const Status done =
        motion.gripper(fingerJoint(settings_.gripper, stage.opening_m), settings_.effort)
            .transform([](double) {})
            .and_then([&] { return motion.toJoints(grasp->pregrasp); })
            .and_then([&] { return stopIf(cancelled); })
            .and_then([&] { return motion.linear(tcp, settings_.insert_velocity_scale); })
            .and_then([&] { return close(motion, stage); })
            .and_then([&] { return attach(stage.part, true); })
            .and_then([&] {
                phase("lifting");
                return motion.linear(lifted);
            })
            .and_then([&]() -> Status {
                const auto joint = motion.gripperJoint();
                if (!joint || fingerOpening(settings_.gripper, *joint) <= settings_.held_min_m)
                {
                    return std::unexpected(
                        std::format("{} slipped out of the fingers while lifting", stage.part));
                }
                return {};
            });
    if (!done)
    {
        return std::unexpected(done.error());
    }
    return *grasp;
}

std::expected<StageRunner::Grasp, std::string> StageRunner::inHand(
    ArmMotion & motion, const Stage & stage, Grasp grasp) const
{
    // Let go of in the scene, the part goes back to where it was last measured.
    if (auto released = attach(stage.part, false); !released)
    {
        return std::unexpected(released.error());
    }
    sleepFor(clock_, rclcpp::Duration(settings_.scene_settle));
    const auto poses = scene_->objectPoses({stage.part});
    if (auto held = attach(stage.part, true); !held)
    {
        return std::unexpected(held.error());
    }
    if (!poses)
    {
        return std::unexpected(poses.error());
    }
    if (!poses->contains(stage.part))
    {
        return std::unexpected(
            std::format("{} is not in MoveIt's scene to see in the fingers", stage.part));
    }
    const Eigen::Isometry3d in_part = poses->at(stage.part).inverse() * motion.tcpPose();
    const Eigen::Isometry3d off = grasp.in_part.inverse() * in_part;
    RCLCPP_INFO(
        logger_,
        "The %s sits %.1f mm and %.0f degrees off its grasp",
        stage.part.c_str(),
        1000.0 * off.translation().norm(),
        Eigen::AngleAxisd(off.linear()).angle() * 180.0 / std::numbers::pi);
    grasp.in_part = in_part;
    return grasp;
}

StageRunner::Status StageRunner::place(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & mate,
    const Grasp & grasp,
    AllowedContacts & allowed,
    const Phase & phase,
    const Cancelled & cancelled) const
{
    phase("approaching");
    const bool learned_here = std::ranges::contains(settings_.policy_stages, stage.name);
    const Eigen::Isometry3d start = mate * partOnMate(stage, grasp.start_left);
    const auto above = motion.ik(backedOff(stage, start, stage.approach_m) * grasp.in_part);
    if (!above)
    {
        return std::unexpected(std::format("above {}'s mate: {}", stage.part, above.error()));
    }
    const auto finish = [&]() -> Status {
        if (learned_here)
        {
            phase("inserting (learned)");
            return learned(stage, cancelled);
        }
        switch (stage.motion)
        {
            case StageMotion::kScrew:
                // The thread holds the part from here: it turns as part of the world, the fingers
                // on it.
                return attach(stage.part, false)
                    .and_then([&]() -> Status {
                        if (!stage.guide)
                        {
                            return {};
                        }
                        // Centred on the thread's axis and turned to its phase out of contact,
                        // then down to where the screw starts: the thread takes a part only
                        // within its play.
                        const auto aim = alignGuided(
                            motion,
                            stage,
                            *stage.guide,
                            start,
                            Eigen::Vector3d::Zero(),
                            Aim{.held = grasp.in_part});
                        if (!aim)
                        {
                            return std::unexpected(aim.error());
                        }
                        // A compliant screw goes on to touch the thread itself.
                        if (motion.hasGuardedController())
                        {
                            return {};
                        }
                        const auto in_start = seen(stage, start);
                        if (!in_start)
                        {
                            return std::unexpected(in_start.error());
                        }
                        return moveGuided(
                            motion, stage, start, *in_start, 0.0, aim->correction, aim->held, 0.0);
                    })
                    .and_then([&] {
                        return motion.hasGuardedController() ? screwCompliant(
                                                                   motion,
                                                                   stage,
                                                                   start,
                                                                   grasp.in_part,
                                                                   grasp.start_left,
                                                                   phase)
                                                             : screw(
                                                                   motion,
                                                                   stage,
                                                                   mate,
                                                                   grasp.in_part,
                                                                   grasp.start_left,
                                                                   phase,
                                                                   cancelled);
                    });
            case StageMotion::kTwist:
                phase("twisting");
                if (motion.hasGuardedController())
                {
                    return twistCompliant(motion, stage, start, grasp.in_part);
                }
                return turn(motion, stage, mate, grasp.in_part, 1.0, 0.0);
            case StageMotion::kInsert:
                if (stage.guide.has_value())
                {
                    const InsertGuide & guide = *stage.guide;
                    // Seen in the scene from here, the part moves as part of the world.
                    return attach(stage.part, false).and_then([&] {
                        return guided(motion, stage, guide, mate, grasp.in_part, cancelled);
                    });
                }
                break;
        }
        return {};
    };
    // A guided insert comes straight in only to where its guided moves start, a compliant twist
    // to short of its seat: it presses the part on itself.
    Eigen::Isometry3d in_to = start;
    if (stage.guide)
    {
        in_to = backedOff(stage, start, stage.guide->from_m);
    }
    else if (stage.motion == StageMotion::kTwist && motion.hasGuardedController())
    {
        in_to = backedOff(stage, start, kTwistGapM);
    }
    if (learned_here)
    {
        // Where the policy's episodes started: the goal turned back by the stage's turn, with no
        // thread's lift, back along the approach to a guided insert's guide start, else by
        // approach_m.
        Eigen::Isometry3d entry = stage.goal;
        entry.translate(stage.release_m * stage.approach_axis);
        entry.rotate(Eigen::AngleAxisd(-stageTurn(stage), Eigen::Vector3d::UnitZ()));
        const bool guided_insert = stage.motion == StageMotion::kInsert && stage.guide;
        in_to =
            backedOff(stage, mate * entry, guided_insert ? stage.guide->from_m : stage.approach_m);
    }
    return motion.toJoints(*above)
        .and_then([&] { return allowed.add(stage.contacts); })
        .and_then([&] { return stopIf(cancelled); })
        .and_then([&] {
            phase("inserting");
            return motion.linear(in_to * grasp.in_part, settings_.insert_velocity_scale);
        })
        .and_then(finish)
        .and_then([&] {
            phase("releasing");
            return motion.gripper(fingerJoint(settings_.gripper, stage.opening_m), settings_.effort)
                .transform([](double) {});
        })
        .and_then([&]() -> Status {
            // A learned insertion leaves the part in the fingers' frame until it is let go.
            const bool detached =
                !learned_here && (stage.motion == StageMotion::kScrew || stage.guide);
            return detached ? Status() : attach(stage.part, false);
        })
        .and_then([&]() -> Status {
            if (!learned_here)
            {
                return {};
            }
            // A learned insertion can end with the fingertips on what the part went into (a nut
            // run down to its base): the arm backs off from there. Only the part's own contacts:
            // a pair of two robot links would be forbidden again when the stage ends, against the
            // SRDF.
            Pairs fingers;
            for (const auto & other : partContacts(stage))
            {
                for (const auto & link : settings_.touch_links)
                {
                    fingers.emplace_back(link, other);
                }
            }
            return allowed.add(fingers);
        })
        .and_then([&] {
            phase("retreating");
            Eigen::Isometry3d clear = motion.tcpPose();
            clear.translation().z() += stage.approach_m;
            return motion.linear(clear);
        });
}

StageRunner::Status StageRunner::learned(const Stage & stage, const Cancelled & cancelled) const
{
    zmq::context_t context(1);
    zmq::socket_t socket(context, zmq::socket_type::req);
    socket.set(zmq::sockopt::linger, 0);
    socket.connect(settings_.policy_endpoint);
    std::array<zmq::const_buffer, 2> request{zmq::str_buffer("run"), zmq::buffer(stage.name)};
    static_cast<void>(zmq::send_multipart(socket, request));
    // On the robot's clock, as the policy's episode runs: a simulator slower than the wall clock
    // takes longer to run one.
    const rclcpp::Time deadline = clock_->now() + rclcpp::Duration(settings_.policy_timeout);
    zmq::pollitem_t item{.socket = socket.handle(), .fd = 0, .events = ZMQ_POLLIN, .revents = 0};
    while (zmq::poll(&item, 1, std::chrono::milliseconds(200)) == 0)
    {
        const bool late = clock_->now() > deadline;
        if (cancelled() || late)
        {
            // The arm back from the policy: the bridge refuses its targets from here.
            zmq::socket_t bridge(context, zmq::socket_type::req);
            bridge.set(zmq::sockopt::linger, 0);
            bridge.connect(settings_.policy_bridge);
            std::array<zmq::const_buffer, 1> stop{zmq::str_buffer("stop")};
            static_cast<void>(zmq::send_multipart(bridge, stop));
            zmq::pollitem_t answered{
                .socket = bridge.handle(), .fd = 0, .events = ZMQ_POLLIN, .revents = 0};
            if (zmq::poll(&answered, 1, std::chrono::milliseconds(1000)) == 0)
            {
                RCLCPP_ERROR(
                    logger_,
                    "The bridge at %s did not answer stop",
                    settings_.policy_bridge.c_str());
            }
            return std::unexpected(
                late ? std::format(
                           "the {} policy took over {} s",
                           stage.name,
                           settings_.policy_timeout.count() / 1000)
                     : std::string("cancelled"));
        }
    }
    std::vector<zmq::message_t> reply;
    static_cast<void>(zmq::recv_multipart(socket, std::back_inserter(reply)));
    if (reply.empty() || reply[0].to_string_view() != "ok" || reply.size() < 3)
    {
        return std::unexpected(
            std::format(
                "the {} policy failed: {}",
                stage.name,
                reply.size() > 1 ? reply[1].to_string() : std::string("no reason given")));
    }
    double let_go_s = -1.0;
    const std::string_view when = reply[2].to_string_view();
    if (std::from_chars(when.data(), when.data() + when.size(), let_go_s).ec != std::errc())
    {
        return std::unexpected(
            std::format("the {} policy's reply is not a time: {}", stage.name, when));
    }
    if (let_go_s < 0.0)
    {
        return std::unexpected(
            std::format("the {} policy did not let go of {} in time", stage.name, stage.part));
    }
    RCLCPP_INFO(
        logger_,
        "The %s policy let go of %s after %.1f s",
        stage.name.c_str(),
        stage.part.c_str(),
        let_go_s);
    // The bridge pauses Servo as the policy ends, but asynchronously: a move started at once can
    // still be preempted by its last commands.
    sleepFor(clock_, rclcpp::Duration::from_seconds(0.5));
    return {};
}

std::expected<double, std::string> StageRunner::check(const Stage & stage) const
{
    sleepFor(clock_, rclcpp::Duration(settings_.settle));
    const auto ended = locate(*scene_, stage);
    if (!ended)
    {
        return std::unexpected(ended.error());
    }
    const Eigen::Isometry3d goal = ended->second * stage.goal;
    const Eigen::Isometry3d & now = ended->first;
    const double error_m = (now.translation() - goal.translation()).norm();
    const double tilt_rad =
        std::acos(std::clamp(goal.linear().col(2).dot(now.linear().col(2)), -1.0, 1.0));
    // The turn about the goal's z, up to the part's symmetry; it counts where the stage turns.
    const Eigen::Vector3d x_in_goal = goal.linear().transpose() * now.linear().col(0);
    const double period_rad = 2.0 * std::numbers::pi / stage.symmetry;
    const double yaw_rad = std::remainder(std::atan2(x_in_goal.y(), x_in_goal.x()), period_rad);
    const bool turns = stage.motion != StageMotion::kInsert;
    const double tolerance_m =
        stage.goal_tolerance_m > 0.0 ? stage.goal_tolerance_m : settings_.goal_tolerance_m;
    const double tolerance_rad =
        stage.goal_tolerance_rad > 0.0 ? stage.goal_tolerance_rad : settings_.goal_tolerance_rad;
    // A part with no symmetry about its axis (a plug) must end turned right even when inserted;
    // a screwed part's turn at its height is its thread's, so its position says it all.
    const bool aligned = stage.motion != StageMotion::kScrew && (stage.symmetry == 1 || turns);
    if (error_m > tolerance_m || tilt_rad > tolerance_rad
        || (aligned && std::abs(yaw_rad) > tolerance_rad))
    {
        return std::unexpected(
            std::format(
                "{} ended {:.1f} mm, tilted {:.0f} and turned {:.0f} degrees from its goal",
                stage.part,
                1000.0 * error_m,
                tilt_rad * 180.0 / std::numbers::pi,
                yaw_rad * 180.0 / std::numbers::pi));
    }
    RCLCPP_INFO(
        logger_,
        "Stage %s: %s %.1f mm and %.0f degrees from its goal",
        stage.name.c_str(),
        stage.part.c_str(),
        1000.0 * error_m,
        yaw_rad * 180.0 / std::numbers::pi);
    return error_m;
}

std::expected<StageRunner::Grasp, std::string> StageRunner::chooseGrasp(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & part,
    const Eigen::Isometry3d & mate) const
{
    // A screw may start up to a turn higher: each half turn turns the part, and the TCP, by pi.
    std::vector<double> starts{1.0};
    if (stage.motion == StageMotion::kScrew)
    {
        starts = {1.0, (stage.turns + 0.5) / stage.turns, (stage.turns + 1.0) / stage.turns};
    }
    std::string why;
    for (const auto & grasp : stageGrasps(stage))
    {
        // Back along the TCP's z, which points into the part.
        const Eigen::Isometry3d pregrasp =
            part * grasp * Eigen::Translation3d(0.0, 0.0, -settings_.pregrasp_m);
        auto joints = motion.ik(pregrasp);
        if (!joints)
        {
            why = std::format("above {}: {}", stage.part, joints.error());
            continue;
        }
        for (const double start : starts)
        {
            const Eigen::Isometry3d above =
                backedOff(stage, mate * partOnMate(stage, start), stage.approach_m);
            if (auto over = motion.ik(above * grasp); !over)
            {
                why = std::format("above its mate: {}", over.error());
                continue;
            }
            return Grasp{.in_part = grasp, .pregrasp = std::move(*joints), .start_left = start};
        }
    }
    return std::unexpected(
        std::format("no grasp of {} reaches it and its mate ({})", stage.part, why));
}

StageRunner::Status StageRunner::turn(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & mate,
    const Eigen::Isometry3d & grasp,
    double from,
    double to) const
{
    const double turn_rad = std::abs((from - to) * stageTurn(stage));
    const int steps =
        std::max(1, static_cast<int>(std::ceil(turn_rad / settings_.max_turn_step_rad)));
    for (int i = 1; i <= steps; ++i)
    {
        const double left = from + ((to - from) * i / steps);
        const Eigen::Isometry3d tcp = mate * partOnMate(stage, left) * grasp;
        if (auto moved = motion.linear(tcp, settings_.turn_velocity_scale); !moved)
        {
            return moved;
        }
    }
    return {};
}

StageRunner::Status StageRunner::twistCompliant(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & start,
    const Eigen::Isometry3d & held) const
{
    // Down onto its seat and turned about its own axis where it sits in the fingers; clockwise
    // seen from above turns by the right-hand rule about the downward axis.
    const Eigen::Vector3d axis = -(start.linear() * stage.approach_axis);
    const Eigen::Vector3d point = (motion.tcpPose() * held.inverse()).translation();
    const double turn_rad = stageTurn(stage);
    const auto twisted = motion.screw(
        axis, point, 0.0, std::abs(turn_rad) / (2.0 * std::numbers::pi), turn_rad < 0.0);
    if (!twisted)
    {
        return std::unexpected(twisted.error());
    }
    if (!twisted->seated)
    {
        return std::unexpected(
            std::format("the {} did not twist home: {}", stage.part, twisted->why));
    }
    return {};
}

StageRunner::Status StageRunner::screwCompliant(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & start,
    const Eigen::Isometry3d & held,
    double from,
    const Phase & phase) const
{
    phase("screwing");
    // The part advances against its approach, down the thread's axis, and turns about its own
    // axis where it sits in the fingers; the thread's start may lie up to a turn above where the
    // screw starts.
    const Eigen::Vector3d axis = -(start.linear() * stage.approach_axis);
    const Eigen::Vector3d point = (motion.tcpPose() * held.inverse()).translation();
    const auto screwed = motion.screw(axis, point, stage.pitch_m, (from * stage.turns) + 1.0);
    if (!screwed)
    {
        return std::unexpected(screwed.error());
    }
    if (!screwed->seated)
    {
        return std::unexpected(
            std::format(
                "the thread did not take {}: {} ({:.2f} turns, {:.1f} mm on)",
                stage.part,
                screwed->why,
                screwed->turned_rad / (2.0 * std::numbers::pi),
                1000.0 * screwed->advanced_m));
    }
    return {};
}

StageRunner::Status StageRunner::screw(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & mate,
    const Eigen::Isometry3d & grasp,
    double from,
    const Phase & phase,
    const Cancelled & cancelled) const
{
    const auto limits = motion.jointLimits(settings_.wrist_joint);
    if (!limits)
    {
        return std::unexpected(std::format("the robot has no joint {}", settings_.wrist_joint));
    }
    const double low = limits->first + settings_.wrist_margin_rad;
    const double high = limits->second - settings_.wrist_margin_rad;
    const double whole_rad = std::abs(stageTurn(stage));
    // Which way the wrist turns with the part: IK of the TCP a little further down the thread.
    const auto now = motion.joints();
    const auto ahead =
        motion.ik(mate * partOnMate(stage, from - (kProbeTurnRad / whole_rad)) * grasp);
    if (!now || !ahead || !now->contains(settings_.wrist_joint))
    {
        return std::unexpected("no wrist position to screw from");
    }
    const double wrist_sign =
        ahead->at(settings_.wrist_joint) >= now->at(settings_.wrist_joint) ? 1.0 : -1.0;
    const Eigen::Isometry3d seat = mate * stage.goal;
    // The TCP on the part as the fingers hold it, so a part that sat in them off the grasp is
    // not pulled back to it.
    const auto start = onSeat(stage, seat);
    if (!start)
    {
        return std::unexpected(start.error());
    }
    Eigen::Isometry3d held = (seat * *start).inverse() * motion.tcpPose();
    const double budget_rad =
        ((from * stage.turns) + settings_.screw_search_turns) * 2.0 * std::numbers::pi;
    double turned_rad = 0.0;
    double correction_m = 0.0;
    Eigen::Vector2d lateral_m = Eigen::Vector2d::Zero();
    phase("screwing");
    while (true)
    {
        if (cancelled())
        {
            return std::unexpected("cancelled");
        }
        const auto on_seat = onSeat(stage, seat);
        const auto in_seat = seen(stage, seat);
        if (!on_seat || !in_seat)
        {
            return std::unexpected(on_seat ? in_seat.error() : on_seat.error());
        }
        const double height_m = on_seat->translation().z();
        if (height_m <= settings_.screw_seated_m)
        {
            return {};
        }
        if (turned_rad >= budget_rad)
        {
            return std::unexpected(
                std::format(
                    "the thread did not take {}: {:.1f} mm above its seat after {:.1f} turns",
                    stage.part,
                    1000.0 * height_m,
                    turned_rad / (2.0 * std::numbers::pi)));
        }
        const auto joints = motion.joints();
        if (!joints)
        {
            return std::unexpected("no current joint positions");
        }
        const double wrist = joints->at(settings_.wrist_joint);
        const double room_rad = wrist_sign > 0.0 ? high - wrist : wrist - low;
        if (room_rad < kMinTurnRad)
        {
            phase("regrasping");
            auto regrasped = regrasp(motion, stage, seat, *joints, wrist_sign);
            if (!regrasped)
            {
                return std::unexpected(regrasped.error());
            }
            held = *regrasped;
            phase("screwing");
            continue;
        }
        const double step_rad = std::min(settings_.screw_step_rad, room_rad);
        // Each step goes from the height the turns so far give, not from where the part is seen:
        // before the thread takes it, pressed below where it is, it would sink a preload a step
        // and meet the thread out of its phase. The arm stops short of where it is sent the same
        // way near here: the part's miss of the helix, as seen, is added to the next move.
        const double helix_m = std::max(
            0.0, stage.pitch_m * ((from * whole_rad) - turned_rad) / (2.0 * std::numbers::pi));
        correction_m = std::clamp(
            correction_m + (helix_m - height_m), -stage.pitch_m / 2.0, stage.pitch_m / 2.0);
        // Across the axis the same: the part's offset from it, as seen, is taken off the next aim.
        lateral_m = (lateral_m - in_seat->translation().head<2>())
                        .cwiseMax(-stage.pitch_m / 2.0)
                        .cwiseMin(stage.pitch_m / 2.0);
        Eigen::Isometry3d on_helix = *on_seat;
        on_helix.translation() << lateral_m, helix_m + correction_m;
        const Eigen::Isometry3d target =
            seat * screwStep(stage, on_helix, step_rad, settings_.screw_preload_m) * held;
        if (auto moved = motion.linear(target, settings_.turn_velocity_scale); !moved)
        {
            return moved;
        }
        turned_rad += step_rad;
    }
}

std::expected<Eigen::Isometry3d, std::string> StageRunner::regrasp(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & seat,
    const JointValues & joints,
    double wrist_sign) const
{
    if (auto opened =
            motion.gripper(fingerJoint(settings_.gripper, stage.opening_m), settings_.effort);
        !opened)
    {
        return std::unexpected(opened.error());
    }
    JointValues back = joints;
    back[settings_.wrist_joint] -= wrist_sign * std::numbers::pi;
    if (auto turned = motion.toJoints(back); !turned)
    {
        return std::unexpected(turned.error());
    }
    // The fingers go back to the grasp's height on the part however it moved in them, the grasp
    // of its symmetry nearest the turned TCP.
    const auto on_seat = onSeat(stage, seat);
    if (!on_seat)
    {
        return std::unexpected(on_seat.error());
    }
    const Eigen::Isometry3d part = seat * *on_seat;
    const Eigen::Isometry3d tcp = motion.tcpPose();
    const auto grasps = stageGrasps(stage);
    const auto nearest = std::ranges::min_element(grasps, {}, [&](const Eigen::Isometry3d & grasp) {
        return Eigen::AngleAxisd((part * grasp).linear().transpose() * tcp.linear()).angle();
    });
    if (auto moved = motion.linear(part * *nearest, settings_.insert_velocity_scale); !moved)
    {
        return std::unexpected(moved.error());
    }
    if (auto closed = close(motion, stage); !closed)
    {
        return std::unexpected(closed.error());
    }
    const auto taken = onSeat(stage, seat);
    if (!taken)
    {
        return std::unexpected(taken.error());
    }
    return (seat * *taken).inverse() * motion.tcpPose();
}

std::expected<Eigen::Isometry3d, std::string> StageRunner::onSeat(
    const Stage & stage, const Eigen::Isometry3d & seat) const
{
    return seen(stage, seat).transform([](const Eigen::Isometry3d & in_seat) {
        // Its tilt and its offset from the axis are left out: the next move rights and centres it.
        Eigen::Isometry3d upright = Eigen::Isometry3d::Identity();
        upright.translate(Eigen::Vector3d(0.0, 0.0, in_seat.translation().z()));
        upright.rotate(
            Eigen::AngleAxisd(
                std::atan2(in_seat.linear()(1, 0), in_seat.linear()(0, 0)),
                Eigen::Vector3d::UnitZ()));
        return upright;
    });
}

StageRunner::Status StageRunner::guided(
    ArmMotion & motion,
    const Stage & stage,
    const InsertGuide & guide,
    const Eigen::Isometry3d & mate,
    const Eigen::Isometry3d & lifted,
    const Cancelled & cancelled) const
{
    const double tolerance_m =
        stage.goal_tolerance_m > 0.0 ? stage.goal_tolerance_m : settings_.goal_tolerance_m;
    const Eigen::Isometry3d goal = mate * partOnMate(stage, 0.0);
    auto aim =
        alignGuided(motion, stage, guide, goal, Eigen::Vector3d::Zero(), Aim{.held = lifted});
    if (!aim)
    {
        return std::unexpected(aim.error());
    }
    double before_m = std::numeric_limits<double>::infinity();
    int tries = 0;
    Eigen::Vector3d off = Eigen::Vector3d::Zero();
    // A descent's first guarded push tares out of contact; the next ones keep that tare, so the
    // threshold bounds the whole force on the part.
    bool tared = false;
    const int per_try = static_cast<int>(std::ceil(guide.from_m / guide.step_m)) + 2;
    const int moves = ((guide.tries + 1) * per_try) + 2;
    for (int move = 0; move < moves; ++move)
    {
        if (cancelled())
        {
            return std::unexpected("cancelled");
        }
        const auto in_goal = seen(stage, goal);
        if (!in_goal)
        {
            return std::unexpected(in_goal.error());
        }
        const double left_m = in_goal->translation().dot(stage.approach_axis);
        if (left_m <= tolerance_m)
        {
            return {};
        }
        if (before_m - left_m >= guide.step_m / 2.0)
        {
            const double to_m = std::max(0.0, left_m - guide.step_m) - guide.push_m;
            // A move that cannot be planned counts as one that gained nothing: the next look
            // backs out and tries again.
            const auto moved = settings_.guarded
                                   ? pushGuided(motion, stage, goal, left_m - to_m, tared)
                                   : moveGuided(
                                         motion,
                                         stage,
                                         goal,
                                         *in_goal,
                                         to_m,
                                         off + aim->correction,
                                         aim->held,
                                         aim->turn_rad);
            if (!moved)
            {
                RCLCPP_WARN(logger_, "A guided move failed: %s", moved.error().c_str());
            }
            tared = settings_.guarded && moved.has_value();
            before_m = left_m;
            continue;
        }
        if (++tries > guide.tries)
        {
            return std::unexpected(
                std::format(
                    "{} stuck {:.1f} mm short of its goal after {} tries",
                    stage.part,
                    1000.0 * left_m,
                    guide.tries));
        }
        // Back out to the start, align again and come in at the next point of a spiral, turned
        // by the next of the search's turns.
        off = searchOffset(stage, guide, tries);
        aim->turn_rad = searchTurn(guide, tries);
        aim = moveGuided(
                  motion,
                  stage,
                  goal,
                  *in_goal,
                  guide.from_m,
                  off + aim->correction,
                  aim->held,
                  aim->turn_rad)
                  .and_then([&] { return alignGuided(motion, stage, guide, goal, off, *aim); });
        if (!aim)
        {
            return std::unexpected(aim.error());
        }
        before_m = std::numeric_limits<double>::infinity();
        // The moves out went through MoveIt: the next push takes a new tare.
        tared = false;
    }
    return std::unexpected(std::format("{} did not reach its goal in {} moves", stage.part, moves));
}

std::expected<StageRunner::Aim, std::string> StageRunner::alignGuided(
    ArmMotion & motion,
    const Stage & stage,
    const InsertGuide & guide,
    const Eigen::Isometry3d & goal,
    const Eigen::Vector3d & off,
    Aim aim) const
{
    const Eigen::Vector3d & axis = stage.approach_axis;
    for (int move = 0; move <= kAlignMoves; ++move)
    {
        const auto in_goal = seen(stage, goal);
        if (!in_goal)
        {
            return std::unexpected(in_goal.error());
        }
        const Eigen::Vector3d across =
            in_goal->translation() - (in_goal->translation().dot(axis) * axis) - off;
        const Eigen::Isometry3d aimed =
            goalTurn(stage, *in_goal) * turnedAbout(stage, aim.turn_rad);
        const double angle_rad =
            Eigen::AngleAxisd(aimed.linear().transpose() * in_goal->linear()).angle();
        if (across.norm() <= guide.align_m && angle_rad <= guide.align_rad)
        {
            return aim;
        }
        if (move == kAlignMoves)
        {
            break;
        }
        // The arm stops a little short of where it is sent, the same way each time near here:
        // the misses add up into the aim.
        aim.correction -= across;
        if (auto moved = moveGuided(
                motion,
                stage,
                goal,
                *in_goal,
                guide.from_m,
                off + aim.correction,
                aim.held,
                aim.turn_rad);
            !moved)
        {
            RCLCPP_WARN(logger_, "An aligning move failed: %s", moved.error().c_str());
            return aim;
        }
    }
    RCLCPP_WARN(logger_, "The %s is not aligned after %d moves", stage.part.c_str(), kAlignMoves);
    return aim;
}

StageRunner::Status StageRunner::moveGuided(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & goal,
    const Eigen::Isometry3d & in_goal,
    double left_m,
    const Eigen::Vector3d & off,
    const Eigen::Isometry3d & held,
    double turn_rad) const
{
    Eigen::Isometry3d target = goal;
    target.translate((left_m * stage.approach_axis) + off);
    return motion.linear(
        target * goalTurn(stage, in_goal) * turnedAbout(stage, turn_rad) * held,
        settings_.insert_velocity_scale);
}

StageRunner::Status StageRunner::pushGuided(
    ArmMotion & motion,
    const Stage & stage,
    const Eigen::Isometry3d & goal,
    double distance_m,
    bool keep_tare) const
{
    // Deeper is against the approach axis, which is in the goal's frame.
    const Eigen::Vector3d inward = -(goal.linear() * stage.approach_axis);
    const auto pushed = motion.guarded(
        inward, distance_m, settings_.insert_speed_m_s, settings_.insert_force_n, keep_tare);
    if (!pushed)
    {
        return std::unexpected(pushed.error());
    }
    RCLCPP_INFO(
        logger_,
        "Guarded push of the %s: %.2f mm of %.2f, %s at %.1f N",
        stage.part.c_str(),
        1000.0 * pushed->travelled_m,
        1000.0 * distance_m,
        pushed->stopped ? "stopped" : "ended",
        pushed->force_n.dot(inward));
    return {};
}

std::expected<Eigen::Isometry3d, std::string> StageRunner::seen(
    const Stage & stage, const Eigen::Isometry3d & frame) const
{
    sleepFor(clock_, rclcpp::Duration(settings_.scene_settle));
    const auto poses = scene_->objectPoses({stage.part});
    if (!poses)
    {
        return std::unexpected(poses.error());
    }
    if (!poses->contains(stage.part))
    {
        return std::unexpected(std::format("MoveIt's scene has no {} in the world", stage.part));
    }
    return frame.inverse() * poses->at(stage.part);
}

StageRunner::Status StageRunner::close(ArmMotion & motion, const Stage & stage) const
{
    if (stage.width_m > 0.0)
    {
        // Straight to the part's width less the squeeze: the fingers stop on the part, or their
        // drives hold that squeeze against it, and a wide part leaves no long close to time out.
        const double finger_m = std::max(
            settings_.gripper.minOpening() / 2.0, (stage.width_m / 2.0) - settings_.squeeze_m);
        const auto joint =
            motion.gripper(fingerJoint(settings_.gripper, finger_m), settings_.effort);
        if (!joint)
        {
            return std::unexpected(joint.error());
        }
        RCLCPP_INFO(
            logger_,
            "The fingers closed to %.1f mm apart",
            2000.0 * fingerOpening(settings_.gripper, *joint));
        return {};
    }
    const auto joint = motion.gripper(settings_.gripper.closedJoint(), settings_.effort);
    if (!joint)
    {
        return std::unexpected(joint.error());
    }
    const double finger = fingerOpening(settings_.gripper, *joint);
    RCLCPP_INFO(logger_, "The fingers closed %.1f mm apart", 2000.0 * finger);
    if (finger <= settings_.held_min_m)
    {
        return std::unexpected(
            std::format("the fingers closed on nothing ({:.1f} mm apart)", 2000.0 * finger));
    }
    // At most half its width further in: a thin part (a plug) is not squeezed to nothing.
    const double squeezed_m = std::max(
        settings_.gripper.minOpening() / 2.0, finger - std::min(settings_.squeeze_m, finger / 2.0));
    const auto squeezed =
        motion.gripper(fingerJoint(settings_.gripper, squeezed_m), settings_.effort);
    if (!squeezed)
    {
        return std::unexpected(squeezed.error());
    }
    return {};
}

StageRunner::Status StageRunner::allow(const Pairs & pairs, bool allowed) const
{
    if (pairs.empty())
    {
        return {};
    }
    auto request = std::make_shared<deft_msgs::srv::AllowContacts::Request>();
    for (const auto & [first, second] : pairs)
    {
        request->first.push_back(first);
        request->second.push_back(second);
    }
    request->allowed = allowed;
    return callService<deft_msgs::srv::AllowContacts>(
        allow_client_, request, settings_.service_timeout);
}

StageRunner::Status StageRunner::attach(const std::string & part, bool attach) const
{
    auto request = std::make_shared<deft_msgs::srv::AttachPart::Request>();
    request->part = part;
    request->attach = attach;
    return callService<deft_msgs::srv::AttachPart>(
        attach_client_, request, settings_.service_timeout);
}

}  // namespace deft_skills
