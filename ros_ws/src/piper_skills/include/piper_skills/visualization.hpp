#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <opencv2/core.hpp>
#include <piper_msgs/msg/detected_object.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "piper_skills/grasp_selection.hpp"

namespace piper_skills
{

/**
 * @brief Points as an x, y, z float32 cloud.
 * @param[in] points The points, metres, in `frame`.
 * @param[in] frame The frame they are in.
 * @param[in] stamp When they were seen.
 * @return The cloud, one row.
 */
[[nodiscard]] sensor_msgs::msg::PointCloud2 pointCloud(
    const std::vector<Eigen::Vector3d> & points,
    const std::string & frame,
    const builtin_interfaces::msg::Time & stamp);

/**
 * @brief Found objects as their boxes and their labels with scores.
 * @details The first marker deletes the earlier ones, so an empty list clears the view.
 * @param[in] objects The objects, their poses and sizes in their own headers' frames.
 * @return One box (namespace `objects`) and one label (`labels`) an object.
 */
[[nodiscard]] visualization_msgs::msg::MarkerArray objectMarkers(
    const std::vector<piper_msgs::msg::DetectedObject> & objects);

/**
 * @brief Grasps as gripper outlines: two fingers as long as the pads, the palm and the approach.
 * @details The first marker deletes the earlier ones. Ranked grasps run from yellow (the best)
 * to red; the grasp being tried is drawn green and thicker.
 * @param[in] candidates The grasps, TCP poses in `frame`.
 * @param[in] order Indices into `candidates` to draw, best first.
 * @param[in] tried An index into `candidates` drawn as the grasp being tried, if any.
 * @param[in] pads The finger pads, for the fingers' length.
 * @param[in] frame The frame the grasps are in.
 * @param[in] stamp When the object was seen.
 * @return One line list a grasp (namespace `grasps`).
 */
[[nodiscard]] visualization_msgs::msg::MarkerArray graspMarkers(
    const std::vector<GraspCandidate> & candidates,
    const std::vector<std::size_t> & order,
    std::optional<std::size_t> tried,
    const PadGeometry & pads,
    const std::string & frame,
    const builtin_interfaces::msg::Time & stamp);

/**
 * @brief Tints a mask over an RGB image and writes a label above its box.
 * @param[in,out] rgb The image, 8-bit RGB.
 * @param[in] mask Non-zero where the object is, the image's size, 8-bit.
 * @param[in] text The label, e.g. the prompt and the score.
 * @param[in] index Picks the mask's colour from a fixed palette.
 */
void drawMask(cv::Mat & rgb, const cv::Mat & mask, const std::string & text, std::size_t index);

}  // namespace piper_skills
