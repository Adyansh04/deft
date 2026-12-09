#pragma once

#include <chrono>
#include <expected>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <deft_msgs/srv/allow_contacts.hpp>
#include <deft_msgs/srv/attach_part.hpp>
#include <deft_robot/gripper_model.hpp>
#include <rclcpp/rclcpp.hpp>

#include "deft_skills/arm_motion.hpp"
#include "deft_skills/scene_client.hpp"
#include "deft_skills/task_stages.hpp"

namespace deft_skills
{

/**
 * @brief How a task's stages are run.
 */
struct StageSettings
{
    /**
     * @brief The node keeping the task's parts in MoveIt's scene (task_scene), whose `attach` and
     * `allow_contacts` services the stages call.
     */
    std::string scene_node{"/task_scene"};

    /**
     * @brief The robot links a held part may touch: the gripper's.
     */
    std::vector<std::string> touch_links;

    /**
     * @brief The gripper's joint against the opening between its pads (the robot's profile), and
     * the effort it closes with (the gripper controller's units). Stages give each finger's
     * opening from closed in metres; the model turns it into the joint.
     */
    deft_robot::GripperModel gripper{{0.0, 1.0}, {0.0, 1.0}};
    double effort{1.0};

    /**
     * @brief A finger that stops at or below this opening from closed holds nothing, metres.
     */
    double held_min_m{0.002};

    /**
     * @brief Once the fingers stop on a part they are sent this much further in, metres: a squeeze
     * within the finger drives' force limit, so they keep the part centred between them.
     */
    double squeeze_m{0.003};

    /**
     * @brief How far above a grasp the fingers come down from, and how far a grasped part is
     * lifted, metres.
     */
    double pregrasp_m{0.06};
    double lift_m{0.06};

    /**
     * @brief Speed scalings, 0 to 1, of the moves onto the mate and of the turns.
     */
    double insert_velocity_scale{0.1};
    double turn_velocity_scale{0.6};

    /**
     * @brief Guarded moves: whether the robot has them. A guided insert's moves onto the mate
     * then stop once the part presses along them with more than `insert_force_n` (N), at
     * `insert_speed_m_s` (m/s); without them it pushes by position.
     */
    bool guarded{false};
    double insert_force_n{10.0};
    double insert_speed_m_s{0.01};

    /**
     * @brief The largest turn of one straight move of a twist, radians.
     */
    double max_turn_step_rad{1.5708};

    /**
     * @brief The joint that turns the TCP about its z, and how far from its limits a screw stops
     * to regrasp, radians.
     */
    std::string wrist_joint;
    double wrist_margin_rad{0.15};

    /**
     * @brief How long MoveIt's scene takes to show a part where it was last measured.
     */
    std::chrono::milliseconds scene_settle{300};

    /**
     * @brief How a screw follows its thread: the turn of each move, radians; how far below the
     * height its thread gives it the part is pressed, and how near its seat it counts as seated,
     * metres; and how many turns beyond its thread's it may take to find the thread's start.
     */
    double screw_step_rad{0.785};
    double screw_preload_m{0.0005};
    double screw_seated_m{0.0005};
    double screw_search_turns{1.5};

    /**
     * @brief How long a released part settles before its pose is checked, and how far from its
     * goal it may end: metres, and radians about any axis.
     */
    std::chrono::milliseconds settle{1000};
    double goal_tolerance_m{0.003};
    double goal_tolerance_rad{0.35};

    /**
     * @brief Taking a stage apart: how far above its start a part is let go, and how far from its
     * start it may end, metres.
     */
    double drop_m{0.002};
    double start_tolerance_m{0.005};

    /**
     * @brief Taking a stage apart with guarded moves: the force against pulling the part off its
     * mate past which it is held on, N.
     */
    double pull_force_n{30.0};

    /**
     * @brief Taking a screw or a twist apart with guarded moves: the torque about its axis a turn
     * may reach before it counts as held back, N m. A part turned home takes more to start than
     * to run on.
     */
    double breakaway_torque_nm{1.0};

    /**
     * @brief The longest wait for task_scene's services.
     */
    std::chrono::milliseconds service_timeout{3000};

    /**
     * @brief The stages a trained policy inserts instead of the scripted moves (deft_lerobot's
     * run_policy.py serving them at `policy_endpoint`), from where the policy's episodes started
     * (the goal turned back by the stage's turn, backed off to a guided insert's guide start or by
     * the approach) until it has let go; the longest that
     * may take; and the bridge the policy moves the arm through, told to stop when a stage is
     * cancelled. No stages: every stage is scripted.
     */
    std::vector<std::string> policy_stages;
    std::string policy_endpoint;
    std::string policy_bridge;
    std::chrono::milliseconds policy_timeout{120000};
};

/**
 * @class StageRunner
 * @brief Runs the stages of a task (`task.yaml`) with the arm, through MoveIt.
 * @details A stage takes its part where MoveIt's scene has it (task_scene keeps the parts' poses
 * there), grasps it with the grasp of its symmetry that the arm reaches at the part and above its
 * mate (a screw may start up to a turn higher up its thread for that) and lifts it. It then looks
 * where the part sits in the fingers (in the scene, let go of for a moment) and brings it, not
 * the grasp, above its mate and down onto it in a straight line. A screw then runs on a robot
 * with a guarded motion controller as a compliant screw (ArmMotion::screw()) from its guide's
 * alignment out of contact; without one, it turns the part in straight moves of `screw_step_rad`
 * from where MoveIt's scene sees it, pressed a little below the height its thread gives it, so
 * the thread sets the descent, until it is seated, and whenever the wrist nears its limit the
 * fingers let go, the wrist turns back half a turn and the fingers take the part again at the
 * grasp's height on it. A twist turns the part in place in moves of at most
 * `max_turn_step_rad`. An insert with a guide (InsertGuide) goes its last millimetres in moves from
 * where the scene sees the part, searching round the axis where it sticks. The
 * fingers let go, the arm rises and the part's pose is checked against its goal. The fingers may
 * touch the part, and the stage's contacts are allowed, only while the stage runs; the part and
 * the fingers may touch what the part rests on until it is lifted.
 *
 * @note Every call blocks until done and must come from a thread that no executor of the node
 * runs on; the services' answers come on the callback group given at construction.
 */
class StageRunner
{
public:
    /**
     * @brief Called with each phase a stage enters.
     */
    using Phase = std::function<void(const char *)>;

    /**
     * @brief Returns true once the stage is to stop.
     */
    using Cancelled = std::function<bool()>;

    /**
     * @brief Offers the stages of a task.
     *
     * @param[in] node The node that calls task_scene's services.
     * @param[in] group A callback group that answers the services while a stage runs.
     * @param[in] scene MoveIt's planning scene, where the parts are.
     * @param[in] stages The task's stages.
     * @param[in] settings Services, gripper, speeds and tolerances.
     */
    StageRunner(
        rclcpp::Node & node,
        const rclcpp::CallbackGroup::SharedPtr & group,
        std::shared_ptr<const SceneClient> scene,
        std::vector<Stage> stages,
        StageSettings settings);

    /**
     * @brief Runs one stage.
     *
     * @param[in] motion The arm and the gripper.
     * @param[in] name The stage's name.
     * @param[in] phase Told each phase the stage enters.
     * @param[in] cancelled Asked between moves whether to stop.
     *
     * @return How far the part ended from its goal, metres, or why the stage failed.
     */
    [[nodiscard]] std::expected<double, std::string> run(
        ArmMotion & motion,
        const std::string & name,
        const Phase & phase,
        const Cancelled & cancelled);

    /**
     * @brief Takes one stage apart: its part off its mate and back where it lay before the stage.
     * @details The fingers take the part where it sits with a grasp of the stage's that the arm
     * reaches there and above the part's start; with a guarded motion controller the arm then gives
     * way across the part's axis to centre over it. A screw is turned up its thread and a twist
     * back to its entry, in moves of at most `max_turn_step_rad`, each from where the part is
     * measured with the arm at rest, so a turn the fingers slip on is made up, until it is where
     * its motion started or its moves stop gaining on it: with a guarded motion controller about
     * the part's own axis and compliant across it (a twist pressed lightly onto its seat, a screw
     * drawn lightly out), else stiff about its mate's axis. The part then backs off along the axis
     * its goal gives it on its mate (with a guarded motion controller, a guarded pull that a force
     * past `pull_force_n` stops, compliant across that axis for a part that turned on) and is
     * lifted, and fails the stage if it left the fingers. The arm carries it above its start,
     * lowers it to `drop_m` above, lets go and rises. A task takes its stages apart in reverse
     * order: each part comes off the way it went on, which nothing put on later blocks.
     *
     * @param[in] motion The arm and the gripper.
     * @param[in] name The stage's name.
     * @param[in] phase Told each phase the stage enters.
     * @param[in] cancelled Asked between moves whether to stop.
     *
     * @return How far the part ended from its start, metres, or why it failed.
     */
    [[nodiscard]] std::expected<double, std::string> takeApart(
        ArmMotion & motion,
        const std::string & name,
        const Phase & phase,
        const Cancelled & cancelled);

private:
    using Pairs = std::vector<std::pair<std::string, std::string>>;
    using Status = std::expected<void, std::string>;

    // Contacts allowed while a stage runs, forbidden again when it ends however it ends.
    class AllowedContacts
    {
    public:
        explicit AllowedContacts(StageRunner & runner);
        ~AllowedContacts();
        AllowedContacts(const AllowedContacts &) = delete;
        AllowedContacts & operator=(const AllowedContacts &) = delete;
        AllowedContacts(AllowedContacts &&) = delete;
        AllowedContacts & operator=(AllowedContacts &&) = delete;
        Status add(const Pairs & pairs);
        Status remove(const Pairs & pairs);

    private:
        StageRunner & runner_;
        Pairs pairs_;
    };

    struct Grasp
    {
        Eigen::Isometry3d in_part;
        JointValues pregrasp;
        // Where on the path the motion starts, as partOnMate's share: above 1 a screw starts
        // higher up the thread, which turns the part to where the wrist reaches it.
        double start_left{1.0};
    };

    [[nodiscard]] std::expected<Grasp, std::string> pick(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & part,
        const Eigen::Isometry3d & mate,
        const Phase & phase,
        const Cancelled & cancelled) const;
    // Turns a screw's or a twist's part, held by the TCP's pose `in_part` on it, off its seat back
    // to where its motion starts, each move from where the part is measured and how the fingers
    // then hold it, so a turn they slip on is made up; returns the TCP's pose on the part at the
    // end.
    [[nodiscard]] std::expected<Eigen::Isometry3d, std::string> turnOff(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & mate,
        const Eigen::Isometry3d & in_part,
        const Cancelled & cancelled) const;
    // Waits until the TCP stops moving, for at most a few seconds on the robot's clock.
    void untilStill(ArmMotion & motion) const;
    // With a guarded motion controller, a slow guarded move of the TCP towards the part's seat
    // (against `off`): with the fingers open it takes the tare; closed on the part, it keeps that
    // tare and gives way across `off`, so the arm centres over the part. Nothing without one.
    [[nodiscard]] Status tareOpen(ArmMotion & motion, const Eigen::Vector3d & off) const;
    [[nodiscard]] Status centreOn(ArmMotion & motion, const Eigen::Vector3d & off) const;
    // The grasp as the part now sits in the fingers, measured in the scene.
    [[nodiscard]] std::expected<Grasp, std::string> inHand(
        ArmMotion & motion, const Stage & stage, Grasp grasp) const;
    [[nodiscard]] Status place(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & mate,
        const Grasp & grasp,
        AllowedContacts & allowed,
        const Phase & phase,
        const Cancelled & cancelled) const;
    [[nodiscard]] std::expected<double, std::string> check(const Stage & stage) const;
    [[nodiscard]] std::expected<Grasp, std::string> chooseGrasp(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & part,
        const Eigen::Isometry3d & mate) const;
    [[nodiscard]] Status turn(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & mate,
        const Eigen::Isometry3d & grasp,
        double from,
        double to) const;
    // Twists the part home from short of its seat through the guarded motion controller, pressed
    // on; `start` is where the twist starts, `held` the TCP on the part.
    [[nodiscard]] Status twistCompliant(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & start,
        const Eigen::Isometry3d & held) const;
    // Screws the part from where it is through the guarded motion controller; `start` is where
    // the part's screw starts, `held` the TCP on the part, `from` its share of the turns to the
    // seat.
    [[nodiscard]] Status screwCompliant(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & start,
        const Eigen::Isometry3d & held,
        double from,
        const Phase & phase) const;
    [[nodiscard]] Status screw(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & mate,
        const Eigen::Isometry3d & grasp,
        double from,
        const Phase & phase,
        const Cancelled & cancelled) const;
    // Lets go, turns the wrist back half a turn, takes the part again; returns the TCP's new pose
    // on the part as onSeat gives it.
    [[nodiscard]] std::expected<Eigen::Isometry3d, std::string> regrasp(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & seat,
        const JointValues & joints,
        double wrist_sign) const;
    // The part as the scene now has it, upright on its seat's axis: its height and turn there.
    [[nodiscard]] std::expected<Eigen::Isometry3d, std::string> onSeat(
        const Stage & stage, const Eigen::Isometry3d & seat) const;
    // The part as the scene now has it, once settled, in a frame.
    [[nodiscard]] std::expected<Eigen::Isometry3d, std::string> seen(
        const Stage & stage, const Eigen::Isometry3d & frame) const;
    // How a guided insert aims: the TCP's pose on the part, the offset across the axis, in the
    // goal's frame, that the arm's moves are given to land the part where it is meant to be, and
    // the turn about the axis the search is trying.
    struct Aim
    {
        Eigen::Isometry3d held;
        Eigen::Vector3d correction{Eigen::Vector3d::Zero()};
        double turn_rad{0.0};
    };
    // Aligns a guided insert's part out of contact (on `off`), adding each miss to the aim.
    [[nodiscard]] std::expected<Aim, std::string> alignGuided(
        ArmMotion & motion,
        const Stage & stage,
        const InsertGuide & guide,
        const Eigen::Isometry3d & goal,
        const Eigen::Vector3d & off,
        Aim aim) const;
    // Moves the held part to `left_m` from its goal along the axis and `off` across it, turned
    // onto the goal of its symmetry nearest how it sits and then `turn_rad` about the axis.
    [[nodiscard]] Status moveGuided(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & goal,
        const Eigen::Isometry3d & in_goal,
        double left_m,
        const Eigen::Vector3d & off,
        const Eigen::Isometry3d & held,
        double turn_rad) const;
    // Pushes the held part `distance_m` further onto its mate along the axis by a guarded move,
    // stopping on force; `keep_tare` keeps the descent's first tare, taken out of contact.
    [[nodiscard]] Status pushGuided(
        ArmMotion & motion,
        const Stage & stage,
        const Eigen::Isometry3d & goal,
        double distance_m,
        bool keep_tare) const;
    [[nodiscard]] Status guided(
        ArmMotion & motion,
        const Stage & stage,
        const InsertGuide & guide,
        const Eigen::Isometry3d & mate,
        const Eigen::Isometry3d & lifted,
        const Cancelled & cancelled) const;
    // Closes the fingers on the stage's part and squeezes it.
    [[nodiscard]] Status close(ArmMotion & motion, const Stage & stage) const;
    // The stage's insertion by its trained policy, through its service.
    [[nodiscard]] Status learned(const Stage & stage, const Cancelled & cancelled) const;
    [[nodiscard]] Status allow(const Pairs & pairs, bool allowed) const;
    [[nodiscard]] Status attach(const std::string & part, bool attach) const;

    std::shared_ptr<const SceneClient> scene_;
    std::vector<Stage> stages_;
    StageSettings settings_;
    rclcpp::Logger logger_;
    // The robot's: settle times count on it, the simulator's in simulation.
    rclcpp::Clock::SharedPtr clock_;
    rclcpp::Client<deft_msgs::srv::AttachPart>::SharedPtr attach_client_;
    rclcpp::Client<deft_msgs::srv::AllowContacts>::SharedPtr allow_client_;
};

}  // namespace deft_skills
