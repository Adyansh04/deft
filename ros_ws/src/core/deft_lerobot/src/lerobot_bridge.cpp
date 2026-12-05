// Serves LeRobot's plugins, which run in their own Python 3.12 environment outside ROS, over ZMQ:
// the arm's joint state, its cameras' images and an episode marker, and joint targets that become
// gripper goals and either MoveIt Servo joint jogs (collision and limit checked) or a ramped
// reference streamed to the arm's trajectory controller.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <zmq.h>
#include <zmq.hpp>
#include <zmq_addon.hpp>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "control_msgs/msg/joint_jog.hpp"
#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "deft_lerobot/bridge_protocol.hpp"
#include "deft_robot/robot_profile.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "moveit_msgs/srv/servo_command_type.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "urdf/model.hpp"

namespace deft_lerobot
{

using GripperCommand = control_msgs::action::ParallelGripperCommand;
using ServoCommandType = moveit_msgs::srv::ServoCommandType;
using SetBool = std_srvs::srv::SetBool;

namespace
{

std::vector<std::string> withGripper(std::vector<std::string> arm, const std::string & gripper)
{
    arm.push_back(gripper);
    return arm;
}

// An image as rgb8 rows without padding, whichever of rgb8 and bgr8 it came in.
zmq::message_t rgbPixels(const sensor_msgs::msg::Image & image)
{
    zmq::message_t pixels(static_cast<std::size_t>(image.height) * image.width * 3);
    auto * out = static_cast<std::uint8_t *>(pixels.data());
    const bool bgr = image.encoding == "bgr8";
    for (std::uint32_t row = 0; row < image.height; ++row)
    {
        const std::uint8_t * in = &image.data[static_cast<std::size_t>(row) * image.step];
        for (std::uint32_t col = 0; col < image.width; ++col, in += 3, out += 3)
        {
            out[0] = bgr ? in[2] : in[0];
            out[1] = in[1];
            out[2] = bgr ? in[0] : in[2];
        }
    }
    return pixels;
}

}  // namespace

class LeRobotBridge : public rclcpp::Node
{
public:
    explicit LeRobotBridge(const rclcpp::NodeOptions & options)
        : Node("lerobot_bridge", options)
        , robot_(deft_robot::readDrivenArm(*this))
        , arm_joints_(robot_.arm.joints)
        , gripper_joint_(robot_.gripper.joint)
        , servo_(commandsServo(deft_robot::required<std::string>(*this, "command_path")))
        , period_s_(1.0 / deft_robot::required<double>(*this, "jog_rate_hz"))
        , gain_(deft_robot::required<double>(*this, "jog_gain"))
        , max_velocity_rad_s_(deft_robot::required<double>(*this, "max_jog_velocity"))
        , max_lead_rad_(deft_robot::required<double>(*this, "max_lead_rad"))
        , target_timeout_s_(deft_robot::required<double>(*this, "target_timeout_s"))
        , gripper_deadband_m_(deft_robot::required<double>(*this, "gripper_deadband_m"))
        , gripper_effort_nm_(deft_robot::required<double>(*this, "gripper_effort_nm"))
        , max_force_n_(deft_robot::required<double>(*this, "max_force_n"))
        , max_torque_nm_(deft_robot::required<double>(*this, "max_torque_nm"))
        , wrench_topic_(deft_robot::required<std::string>(*this, "wrench_topic"))
        , endpoint_(deft_robot::required<std::string>(*this, "endpoint"))
        , joints_(withGripper(arm_joints_, gripper_joint_))
        , cameras_(deft_robot::required<std::vector<std::string>>(*this, "cameras"))
        , continuous_(arm_joints_.size(), false)
        , measured_(joints_.size(), std::numeric_limits<double>::quiet_NaN())
        , commanded_(joints_.size(), std::numeric_limits<double>::quiet_NaN())
        , effort_(joints_.size(), std::numeric_limits<double>::quiet_NaN())
        , images_(cameras_.size())
        , jog_pub_(
              create_publisher<control_msgs::msg::JointJog>(
                  deft_robot::required<std::string>(*this, "jog_topic"),
                  rclcpp::SystemDefaultsQoS()))
        , command_type_(
              create_client<ServoCommandType>(
                  deft_robot::required<std::string>(*this, "command_type_service")))
        , pause_(create_client<SetBool>(deft_robot::required<std::string>(*this, "pause_service")))
        , gripper_(rclcpp_action::create_client<GripperCommand>(this, robot_.gripper.action))
    {
        if (!servo_)
        {
            if (robot_.arm.trajectory_controller.empty())
            {
                throw std::invalid_argument(
                    "command_path trajectory needs the arm's trajectory controller in robot.yaml");
            }
            reference_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
                "/" + robot_.arm.trajectory_controller + "/joint_trajectory",
                rclcpp::SystemDefaultsQoS());
        }
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            deft_robot::required<std::string>(*this, "joint_state_topic"),
            rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState & msg) { onJointState(msg); });
        // Whichever controller drives the arm says what it commands: the trajectory controller,
        // or a guarded motion controller while it runs instead.
        for (const auto & controller :
             {robot_.arm.trajectory_controller,
              deft_robot::required<std::string>(*this, "guarded_controller")})
        {
            if (controller.empty())
            {
                continue;
            }
            reference_subs_.push_back(
                create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
                    "/" + controller + "/controller_state",
                    rclcpp::SensorDataQoS(),
                    [this](const control_msgs::msg::JointTrajectoryControllerState & msg) {
                        onControllerState(msg);
                    }));
        }
        const auto topics = deft_robot::required<std::vector<std::string>>(*this, "camera_topics");
        if (topics.size() != cameras_.size())
        {
            throw std::invalid_argument("cameras and camera_topics must have the same length");
        }
        for (std::size_t i = 0; i < cameras_.size(); ++i)
        {
            image_subs_.push_back(
                create_subscription<sensor_msgs::msg::Image>(
                    topics[i],
                    rclcpp::SensorDataQoS(),
                    [this, i](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                        onImage(i, std::move(msg));
                    }));
        }
        // Latched: the description comes however late the bridge starts.
        description_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot_description",
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const std_msgs::msg::String & msg) { onDescription(msg.data); });
        if (max_force_n_ > 0.0 || max_torque_nm_ > 0.0)
        {
            wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
                wrench_topic_,
                rclcpp::SensorDataQoS(),
                [this](const geometry_msgs::msg::WrenchStamped & msg) {
                    const std::scoped_lock lock(mutex_);
                    wrench_ = msg.wrench;
                });
        }
        // Latched: a marker given before the bridge started still counts.
        episode_sub_ = create_subscription<std_msgs::msg::String>(
            deft_robot::required<std::string>(*this, "episode_topic"),
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const std_msgs::msg::String & msg) {
                const std::scoped_lock lock(mutex_);
                episode_ = msg.data;
            });
        timer_ = create_wall_timer(std::chrono::duration<double>(period_s_), [this] { jog(); });
        server_ = std::jthread([this](const std::stop_token & stop) { serve(stop); });
        RCLCPP_INFO(
            get_logger(),
            "LeRobot bridge on %s, moving the arm through %s",
            endpoint_.c_str(),
            servo_ ? "MoveIt Servo" : robot_.arm.trajectory_controller.c_str());
    }

private:
    static bool commandsServo(const std::string & path)
    {
        if (path != "servo" && path != "trajectory")
        {
            throw std::invalid_argument(
                std::format("command_path is '{}': servo or trajectory expected", path));
        }
        return path == "servo";
    }

    void onJointState(const sensor_msgs::msg::JointState & msg)
    {
        if (msg.position.size() != msg.name.size())
        {
            return;
        }
        const bool efforts = msg.effort.size() == msg.name.size();
        const std::scoped_lock lock(mutex_);
        for (std::size_t i = 0; i < msg.name.size(); ++i)
        {
            const auto joint = std::ranges::find(joints_, msg.name[i]);
            if (joint != joints_.end())
            {
                const auto k = static_cast<std::size_t>(std::distance(joints_.begin(), joint));
                measured_[k] = msg.position[i];
                if (efforts)
                {
                    effort_[k] = msg.effort[i];
                }
            }
        }
        // The gripper controller publishes no command: its measured opening stands in.
        commanded_.back() = measured_.back();
        stamp_s_ = rclcpp::Time(msg.header.stamp).seconds();
    }

    void onDescription(const std::string & description)
    {
        urdf::Model model;
        if (!model.initString(description))
        {
            RCLCPP_ERROR(get_logger(), "The robot description does not parse as a URDF");
            return;
        }
        std::vector<bool> continuous(arm_joints_.size(), false);
        std::string names;
        for (std::size_t i = 0; i < arm_joints_.size(); ++i)
        {
            const auto joint = model.getJoint(arm_joints_[i]);
            continuous[i] = joint && joint->type == urdf::Joint::CONTINUOUS;
            if (continuous[i])
            {
                names += (names.empty() ? "" : ", ") + arm_joints_[i];
            }
        }
        RCLCPP_INFO(
            get_logger(),
            "Jogs take these joints the short way round: %s",
            names.empty() ? "none" : names.c_str());
        const std::scoped_lock lock(mutex_);
        continuous_ = std::move(continuous);
    }

    // Why the force guard stopped the arm, or empty: the wrench off its tare over a limit.
    [[nodiscard]] std::string overForce() const
    {
        if (!wrench_ || !tare_)
        {
            return {};
        }
        const auto & now = *wrench_;
        const auto & tare = *tare_;
        const double force_n = std::hypot(
            now.force.x - tare.force.x, now.force.y - tare.force.y, now.force.z - tare.force.z);
        const double torque_nm = std::hypot(
            now.torque.x - tare.torque.x,
            now.torque.y - tare.torque.y,
            now.torque.z - tare.torque.z);
        if (max_force_n_ > 0.0 && force_n > max_force_n_)
        {
            return std::format(
                "force guard: {:.0f} N at the tool, over {:.0f} N", force_n, max_force_n_);
        }
        if (max_torque_nm_ > 0.0 && torque_nm > max_torque_nm_)
        {
            return std::format(
                "force guard: {:.1f} N m at the tool, over {:.1f} N m", torque_nm, max_torque_nm_);
        }
        return {};
    }

    void onControllerState(const control_msgs::msg::JointTrajectoryControllerState & msg)
    {
        // What the controller sends the joints: its output where it gives one. The trajectory
        // controller's reference is the trajectory's point, which a continuous joint's command can
        // be a whole turn away from.
        const auto & sent = msg.output.positions.size() == msg.joint_names.size()
                                ? msg.output.positions
                                : msg.reference.positions;
        if (sent.size() != msg.joint_names.size())
        {
            return;
        }
        const std::scoped_lock lock(mutex_);
        for (std::size_t i = 0; i < msg.joint_names.size(); ++i)
        {
            const auto joint = std::ranges::find(arm_joints_, msg.joint_names[i]);
            if (joint != arm_joints_.end())
            {
                commanded_[static_cast<std::size_t>(std::distance(arm_joints_.begin(), joint))] =
                    sent[i];
            }
        }
    }

    void onImage(std::size_t camera, sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        if (msg->encoding != "rgb8" && msg->encoding != "bgr8")
        {
            RCLCPP_WARN_ONCE(
                get_logger(), "Images in %s are ignored: rgb8 or bgr8 only", msg->encoding.c_str());
            return;
        }
        const std::scoped_lock lock(mutex_);
        images_[camera] = std::move(msg);
    }

    void jog()
    {
        std::vector<double> target;
        std::vector<double> measured;
        std::vector<bool> continuous;
        bool starting = false;
        bool ending = false;
        {
            const std::scoped_lock lock(mutex_);
            ending = std::exchange(end_control_, false);
            measured = measured_;
            if (!active_)
            {
                if (ending)
                {
                    endControl(measured);
                }
                return;
            }
            if ((now() - target_stamp_).seconds() > target_timeout_s_)
            {
                // No action for a while: the client stopped.
                active_ = false;
                ending = true;
            }
            else if (auto why = overForce(); !why.empty())
            {
                // Targets are refused until a release.
                active_ = false;
                fault_ = std::move(why);
                ending = true;
                RCLCPP_ERROR(get_logger(), "%s: the arm stops", fault_.c_str());
            }
            else
            {
                target = target_;
                continuous = continuous_;
                starting = std::exchange(starting_, false);
            }
        }
        const std::size_t arm = arm_joints_.size();
        const bool known =
            std::ranges::none_of(measured, [](double value) { return std::isnan(value); });
        if (starting)
        {
            // The skills may have moved the gripper since the last client: its goal goes again.
            gripper_goal_m_ = std::numeric_limits<double>::quiet_NaN();
            if (servo_)
            {
                pauseServo(false);
                auto request = std::make_shared<ServoCommandType::Request>();
                request->command_type = ServoCommandType::Request::JOINT_JOG;
                command_type_->async_send_request(request);
            }
            else
            {
                reference_.clear();
            }
        }
        if (servo_)
        {
            const rclcpp::Time stamp = now();
            if (stamp.nanoseconds() == 0)
            {
                // The simulator's clock has not come yet, and Servo aborts on a jog stamped zero.
                return;
            }
            control_msgs::msg::JointJog msg;
            msg.header.stamp = stamp;
            msg.joint_names = arm_joints_;
            msg.velocities.assign(arm, 0.0);
            if (!target.empty() && known)
            {
                msg.velocities = jogVelocities(
                    std::span(target).first(arm),
                    std::span(measured).first(arm),
                    continuous,
                    gain_,
                    max_velocity_rad_s_);
                moveGripper(target.back());
            }
            jog_pub_->publish(msg);
        }
        else if (!target.empty() && known && !ending)
        {
            if (reference_.empty())
            {
                // Control starts where the arm is.
                reference_.assign(
                    measured.begin(), measured.begin() + static_cast<std::ptrdiff_t>(arm));
            }
            reference_ = stepReference(
                std::span(target).first(arm),
                reference_,
                std::span(measured).first(arm),
                continuous,
                max_velocity_rad_s_ * period_s_,
                max_lead_rad_);
            publishReference(reference_);
            moveGripper(target.back());
        }
        if (ending)
        {
            endControl(measured);
        }
    }

    // A client's control ends: Servo is paused (left running, it keeps the arm's controller and
    // preempts the skills' next moves), or the trajectory controller holds the arm where it is.
    void endControl(const std::vector<double> & measured)
    {
        if (servo_)
        {
            pauseServo(true);
        }
        else if (std::ranges::none_of(measured, [](double value) { return std::isnan(value); }))
        {
            publishReference(std::span(measured).first(arm_joints_.size()));
        }
    }

    void publishReference(std::span<const double> positions)
    {
        // Stamped zero: the controller takes it at once, from where it is.
        trajectory_msgs::msg::JointTrajectory msg;
        msg.joint_names = arm_joints_;
        auto & point = msg.points.emplace_back();
        point.positions.assign(positions.begin(), positions.end());
        point.time_from_start = rclcpp::Duration::from_seconds(period_s_);
        reference_pub_->publish(msg);
    }

    void pauseServo(bool paused)
    {
        auto request = std::make_shared<SetBool::Request>();
        request->data = paused;
        pause_->async_send_request(request);
    }

    void moveGripper(double position_m)
    {
        if (std::abs(position_m - gripper_goal_m_) < gripper_deadband_m_
            || !gripper_->action_server_is_ready())
        {
            return;
        }
        gripper_goal_m_ = position_m;
        GripperCommand::Goal goal;
        goal.command.name = {gripper_joint_};
        goal.command.position = {position_m};
        goal.command.effort = {gripper_effort_nm_};
        gripper_->async_send_goal(goal);
    }

    // The ZMQ socket lives and dies in this thread: a socket belongs to one thread.
    void serve(const std::stop_token & stop)
    {
        zmq::socket_t socket(context_, zmq::socket_type::rep);
        socket.set(zmq::sockopt::linger, 0);
        socket.bind(endpoint_);
        while (!stop.stop_requested())
        {
            zmq::pollitem_t item{
                .socket = socket.handle(), .fd = 0, .events = ZMQ_POLLIN, .revents = 0};
            try
            {
                if (zmq::poll(&item, 1, std::chrono::milliseconds(100)) == 0)
                {
                    continue;
                }
                std::vector<zmq::message_t> request;
                static_cast<void>(zmq::recv_multipart(socket, std::back_inserter(request)));
                zmq::send_multipart(socket, handle(request));
            }
            catch (const zmq::error_t & error)
            {
                RCLCPP_ERROR(get_logger(), "ZMQ error on %s: %s", endpoint_.c_str(), error.what());
            }
        }
    }

    // Every request gets a reply, a refusal included: a lost reply strands the client's socket.
    std::vector<zmq::message_t> handle(const std::vector<zmq::message_t> & request)
    {
        const std::string_view command = request.empty() ? "" : request[0].to_string_view();
        if (command == protocol::kObserve)
        {
            return observe();
        }
        if (command == protocol::kAct && request.size() == 2)
        {
            const auto positions = decodePositions(
                std::span(static_cast<const std::byte *>(request[1].data()), request[1].size()),
                joints_.size());
            if (!positions)
            {
                return refuse(positions.error());
            }
            const std::scoped_lock lock(mutex_);
            if (!fault_.empty())
            {
                return refuse(fault_ + " (release to clear)");
            }
            const bool guarded = max_force_n_ > 0.0 || max_torque_nm_ > 0.0;
            if (guarded && !wrench_)
            {
                return refuse(
                    std::format(
                        "no wrench on {}: the force guard needs deft_estimation's "
                        "state_estimator",
                        wrench_topic_));
            }
            target_ = *positions;
            target_stamp_ = now();
            if (!active_)
            {
                active_ = true;
                starting_ = true;
                // The tool's load as it starts (the part held, the arm's own error) is no contact.
                tare_ = wrench_;
            }
            return ok();
        }
        if (command == protocol::kStop)
        {
            // A skill takes the arm back: the client's targets are refused until it releases.
            const std::scoped_lock lock(mutex_);
            active_ = false;
            end_control_ = true;
            fault_ = "stopped by a skill";
            RCLCPP_WARN(get_logger(), "Stopped by a skill: the arm stops");
            return ok();
        }
        if (command == protocol::kRelease)
        {
            const std::scoped_lock lock(mutex_);
            target_stamp_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
            fault_.clear();
            tare_.reset();
            return ok();
        }
        return refuse(std::format("unknown request '{}'", command));
    }

    std::vector<zmq::message_t> observe()
    {
        std::vector<sensor_msgs::msg::Image::ConstSharedPtr> images;
        std::vector<std::byte> state;
        std::string episode;
        {
            const std::scoped_lock lock(mutex_);
            if (std::ranges::any_of(measured_, [](double value) { return std::isnan(value); }))
            {
                return refuse("no joint state yet");
            }
            for (std::size_t i = 0; i < cameras_.size(); ++i)
            {
                if (!images_[i])
                {
                    return refuse(std::format("no image from the {} camera yet", cameras_[i]));
                }
            }
            images = images_;
            state = encodeState(stamp_s_, measured_, commanded_, effort_);
            episode = episode_;
        }
        std::vector<zmq::message_t> reply;
        reply.emplace_back(protocol::kOk);
        reply.emplace_back(state.data(), state.size());
        reply.emplace_back(episode);
        for (std::size_t i = 0; i < cameras_.size(); ++i)
        {
            const auto size = encodeImageSize(images[i]->height, images[i]->width);
            reply.emplace_back(cameras_[i]);
            reply.emplace_back(size.data(), size.size());
            reply.push_back(rgbPixels(*images[i]));
        }
        return reply;
    }

    static std::vector<zmq::message_t> ok()
    {
        std::vector<zmq::message_t> reply;
        reply.emplace_back(protocol::kOk);
        return reply;
    }

    static std::vector<zmq::message_t> refuse(std::string_view reason)
    {
        std::vector<zmq::message_t> reply;
        reply.emplace_back(protocol::kError);
        reply.emplace_back(reason);
        return reply;
    }

    // The arm and gripper from the robot's profile (robot.yaml), first: the members below use it.
    deft_robot::DrivenArm robot_;
    std::vector<std::string> arm_joints_;
    std::string gripper_joint_;
    // Whether targets go to MoveIt Servo as jogs, else to the trajectory controller as references.
    bool servo_;
    double period_s_;
    double gain_;
    double max_velocity_rad_s_;
    double max_lead_rad_;
    double target_timeout_s_;
    double gripper_deadband_m_;
    double gripper_effort_nm_;
    // The force guard's limits off the tare (N, N m; 0: that check is off) and its wrench.
    double max_force_n_;
    double max_torque_nm_;
    std::string wrench_topic_;
    std::string endpoint_;
    // The arm's joints then the gripper's: the order of every position frame.
    std::vector<std::string> joints_;
    // The cameras' names, in the order of the reply's images.
    std::vector<std::string> cameras_;
    // Only the timer's thread uses these two.
    double gripper_goal_m_ = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> reference_;

    // Guards everything below, shared by the executor's callbacks and the ZMQ thread.
    std::mutex mutex_;
    // Which arm joints turn without stops (the URDF's continuous joints).
    std::vector<bool> continuous_;
    std::optional<geometry_msgs::msg::Wrench> wrench_;
    std::optional<geometry_msgs::msg::Wrench> tare_;
    std::string fault_;
    std::vector<double> measured_;
    std::vector<double> commanded_;
    std::vector<double> effort_;
    double stamp_s_ = 0.0;
    std::vector<sensor_msgs::msg::Image::ConstSharedPtr> images_;
    std::string episode_;
    std::vector<double> target_;
    rclcpp::Time target_stamp_;
    bool active_ = false;
    bool starting_ = false;
    bool end_control_ = false;

    rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr jog_pub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr reference_pub_;
    rclcpp::Client<ServoCommandType>::SharedPtr command_type_;
    rclcpp::Client<SetBool>::SharedPtr pause_;
    rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    std::vector<rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr>
        reference_subs_;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> image_subs_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr episode_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    zmq::context_t context_{1};
    // Last: destroyed first, so the server thread stops before what it uses goes.
    std::jthread server_;
};

}  // namespace deft_lerobot

RCLCPP_COMPONENTS_REGISTER_NODE(deft_lerobot::LeRobotBridge)
