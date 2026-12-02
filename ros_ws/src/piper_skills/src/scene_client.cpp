#include "piper_skills/scene_client.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <expected>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/collision_detection/collision_matrix.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace piper_skills
{

SceneClient::SceneClient(
    rclcpp::Node & node,
    const rclcpp::CallbackGroup::SharedPtr & group,
    std::chrono::milliseconds timeout)
    : apply_client_(node.create_client<moveit_msgs::srv::ApplyPlanningScene>(
          "/apply_planning_scene", rclcpp::ServicesQoS(), group))
    , get_client_(node.create_client<moveit_msgs::srv::GetPlanningScene>(
          "/get_planning_scene", rclcpp::ServicesQoS(), group))
    , timeout_(timeout)
{}

std::expected<void, std::string> SceneClient::apply(moveit_msgs::msg::PlanningScene diff) const
{
    if (!apply_client_->service_is_ready())
    {
        return std::unexpected("/apply_planning_scene is not offered: is move_group running?");
    }
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene = std::move(diff);
    request->scene.is_diff = true;
    auto reply = apply_client_->async_send_request(request);
    if (reply.wait_for(timeout_) != std::future_status::ready)
    {
        apply_client_->remove_pending_request(reply);
        return std::unexpected("move_group did not answer /apply_planning_scene");
    }
    if (!reply.get()->success)
    {
        return std::unexpected("move_group refused the change to its scene");
    }
    return {};
}

std::expected<moveit_msgs::msg::PlanningScene, std::string> SceneClient::get(
    std::uint32_t components) const
{
    if (!get_client_->service_is_ready())
    {
        return std::unexpected("/get_planning_scene is not offered: is move_group running?");
    }
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = components;
    auto reply = get_client_->async_send_request(request);
    if (reply.wait_for(timeout_) != std::future_status::ready)
    {
        get_client_->remove_pending_request(reply);
        return std::unexpected("move_group did not answer /get_planning_scene");
    }
    return reply.get()->scene;
}

std::expected<void, std::string> SceneClient::allowContacts(
    const std::vector<std::string> & first,
    const std::vector<std::string> & second,
    bool allowed) const
{
    if (first.size() != second.size() || first.empty())
    {
        return std::unexpected("first and second must name the same, non-zero number of objects");
    }
    const auto current = get(moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX);
    if (!current)
    {
        return std::unexpected(current.error());
    }
    collision_detection::AllowedCollisionMatrix acm(current->allowed_collision_matrix);
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        acm.setEntry(first[i], second[i], allowed);
    }
    moveit_msgs::msg::PlanningScene diff;
    acm.getMessage(diff.allowed_collision_matrix);
    return apply(std::move(diff));
}

ScopedContacts::ScopedContacts(
    const SceneClient & scene,
    std::vector<std::string> first,
    std::vector<std::string> second,
    rclcpp::Logger logger)
    : scene_(&scene)
    , first_(std::move(first))
    , second_(std::move(second))
    , logger_(std::move(logger))
{
    if (const auto allowed = scene_->allowContacts(first_, second_, true); !allowed)
    {
        RCLCPP_WARN(logger_, "Allowing contacts failed: %s", allowed.error().c_str());
    }
}

ScopedContacts::~ScopedContacts()
{
    try
    {
        if (const auto forbidden = scene_->allowContacts(first_, second_, false); !forbidden)
        {
            RCLCPP_WARN(logger_, "Forbidding contacts again failed: %s", forbidden.error().c_str());
        }
    }
    catch (const std::exception & error)
    {
        RCLCPP_ERROR(logger_, "Forbidding contacts again failed: %s", error.what());
    }
}

std::expected<std::map<std::string, Eigen::Isometry3d>, std::string> SceneClient::objectPoses(
    const std::vector<std::string> & ids) const
{
    // Only the objects' geometry carries their poses.
    const auto scene = get(moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY);
    if (!scene)
    {
        return std::unexpected(scene.error());
    }
    std::map<std::string, Eigen::Isometry3d> poses;
    for (const auto & object : scene->world.collision_objects)
    {
        if (std::ranges::find(ids, object.id) != ids.end())
        {
            tf2::fromMsg(object.pose, poses[object.id]);
        }
    }
    return poses;
}

}  // namespace piper_skills
