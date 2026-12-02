#include "piper_skills/visualization.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <format>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "piper_skills/grasp_selection.hpp"

namespace piper_skills
{
namespace
{

using visualization_msgs::msg::Marker;

std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a)
{
    std_msgs::msg::ColorRGBA c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
}

Marker clearAll()
{
    Marker m;
    m.action = Marker::DELETEALL;
    return m;
}

geometry_msgs::msg::Point point(const Eigen::Vector3d & p)
{
    geometry_msgs::msg::Point out;
    out.x = p.x();
    out.y = p.y();
    out.z = p.z();
    return out;
}

// The behind-the-palm stem that shows which way a grasp comes in, metres.
constexpr double kStemM = 0.04;
// Narrowest outline drawn, so a grasp that needs no opening still shows two fingers, metres.
constexpr double kMinOpeningM = 0.01;

}  // namespace

sensor_msgs::msg::PointCloud2 pointCloud(
    const std::vector<Eigen::Vector3d> & points,
    const std::string & frame,
    const builtin_interfaces::msg::Time & stamp)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame;
    cloud.header.stamp = stamp;
    for (std::uint32_t i = 0; i < 3; ++i)
    {
        sensor_msgs::msg::PointField field;
        field.name = std::string(1, "xyz"[i]);
        field.offset = 4 * i;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        cloud.fields.push_back(field);
    }
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(points.size());
    cloud.point_step = 12;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.is_dense = true;
    cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const Eigen::Vector3d & p : points)
    {
        *x = static_cast<float>(p.x());
        *y = static_cast<float>(p.y());
        *z = static_cast<float>(p.z());
        ++x;
        ++y;
        ++z;
    }
    return cloud;
}

visualization_msgs::msg::MarkerArray objectMarkers(
    const std::vector<piper_msgs::msg::DetectedObject> & objects)
{
    visualization_msgs::msg::MarkerArray out;
    out.markers.push_back(clearAll());
    int id = 0;
    for (const auto & object : objects)
    {
        Marker box;
        box.header = object.pose.header;
        box.ns = "objects";
        box.id = id;
        box.type = Marker::CUBE;
        box.pose = object.pose.pose;
        box.scale.x = std::max(object.size.x, 0.005);
        box.scale.y = std::max(object.size.y, 0.005);
        box.scale.z = std::max(object.size.z, 0.005);
        box.color = rgba(0.1F, 0.8F, 1.0F, 0.35F);
        out.markers.push_back(box);
        Marker label;
        label.header = object.pose.header;
        label.ns = "labels";
        label.id = id++;
        label.type = Marker::TEXT_VIEW_FACING;
        label.pose = object.pose.pose;
        label.pose.position.z += (box.scale.z / 2.0) + 0.03;
        label.scale.z = 0.02;
        label.color = rgba(1.0F, 1.0F, 1.0F, 1.0F);
        label.text = std::format("{} {:.2f}", object.label, object.score);
        out.markers.push_back(label);
    }
    return out;
}

visualization_msgs::msg::MarkerArray graspMarkers(
    const std::vector<GraspCandidate> & candidates,
    const std::vector<std::size_t> & order,
    std::optional<std::size_t> tried,
    const PadGeometry & pads,
    const std::string & frame,
    const builtin_interfaces::msg::Time & stamp)
{
    visualization_msgs::msg::MarkerArray out;
    out.markers.push_back(clearAll());
    const auto outline = [&](const GraspCandidate & c, int id) {
        Marker m;
        m.header.frame_id = frame;
        m.header.stamp = stamp;
        m.ns = "grasps";
        m.id = id;
        m.type = Marker::LINE_LIST;
        m.pose.orientation.w = 1.0;
        // TCP frame: z along the approach from the palm to the fingertips, y between the fingers.
        const double half = std::max(c.width_m, kMinOpeningM) / 2.0;
        const double palm = -pads.length_m;
        const std::array<Eigen::Vector3d, 8> ends{
            Eigen::Vector3d(0.0, -half, 0.0),
            Eigen::Vector3d(0.0, -half, palm),
            Eigen::Vector3d(0.0, half, 0.0),
            Eigen::Vector3d(0.0, half, palm),
            Eigen::Vector3d(0.0, -half, palm),
            Eigen::Vector3d(0.0, half, palm),
            Eigen::Vector3d(0.0, 0.0, palm),
            Eigen::Vector3d(0.0, 0.0, palm - kStemM),
        };
        for (const Eigen::Vector3d & e : ends)
        {
            m.points.push_back(point(c.tcp * e));
        }
        return m;
    };
    const auto count = static_cast<float>(std::max<std::size_t>(order.size(), 1));
    for (std::size_t rank = 0; rank < order.size(); ++rank)
    {
        Marker m = outline(candidates[order[rank]], static_cast<int>(rank));
        m.scale.x = 0.0015;
        // Yellow for the best, to red for the last.
        m.color = rgba(1.0F, 1.0F - (static_cast<float>(rank) / count), 0.0F, 0.8F);
        out.markers.push_back(m);
    }
    if (tried && *tried < candidates.size())
    {
        Marker m = outline(candidates[*tried], static_cast<int>(order.size()));
        m.scale.x = 0.004;
        m.color = rgba(0.1F, 1.0F, 0.1F, 1.0F);
        out.markers.push_back(m);
    }
    return out;
}

void drawMask(cv::Mat & rgb, const cv::Mat & mask, const std::string & text, std::size_t index)
{
    static const std::array<cv::Scalar, 5> kPalette{
        cv::Scalar(255, 60, 60),
        cv::Scalar(60, 200, 255),
        cv::Scalar(60, 220, 60),
        cv::Scalar(255, 200, 0),
        cv::Scalar(220, 60, 220),
    };
    const cv::Scalar & colour = kPalette.at(index % kPalette.size());
    cv::Mat blended;
    cv::addWeighted(rgb, 0.45, cv::Mat(rgb.size(), rgb.type(), colour), 0.55, 0.0, blended);
    blended.copyTo(rgb, mask);
    const cv::Rect box = cv::boundingRect(mask);
    cv::rectangle(rgb, box, colour, 2);
    const cv::Point at(box.x, std::max(box.y - 6, 14));
    cv::putText(rgb, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv::LINE_AA);
}

}  // namespace piper_skills
