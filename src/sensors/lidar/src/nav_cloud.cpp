// LIORF expects ring (uint16) and time (float seconds from header.stamp).
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using Scan = livox_ros_driver2::msg::CustomMsg;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mid360_nav_cloud");
  auto frame = node->declare_parameter<std::string>("lidar_frame", "laser_link");
  auto pub = node->create_publisher<Cloud>("points", rclcpp::SensorDataQoS());
  auto sub = node->create_subscription<Scan>(
    "scan", rclcpp::SensorDataQoS(), [pub, frame](Scan::UniquePtr scan) {
      auto &points = scan->points;
      points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
        const auto tag = p.tag & 0x30;
        return p.line >= 4 || (tag != 0 && tag != 0x10) ||
               !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
      }), points.end());
      if (points.empty()) return;
      // LIORF uses the final point to determine scan end time.
      const auto earlier = [](const auto &a, const auto &b) {
        return a.offset_time < b.offset_time;
      };
      if (!std::is_sorted(points.begin(), points.end(), earlier))
        std::stable_sort(points.begin(), points.end(), earlier);

      auto cloud = std::make_unique<Cloud>();
      cloud->header = scan->header;
      cloud->header.frame_id = frame;
      cloud->height = 1;
      cloud->is_dense = true;
      sensor_msgs::PointCloud2Modifier modifier(*cloud);
      modifier.setPointCloud2Fields(6, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
        "z", 1, Field::FLOAT32, "intensity", 1, Field::FLOAT32,
        "time", 1, Field::FLOAT32, "ring", 1, Field::UINT16);
      cloud->point_step = 24;  // keep float fields aligned
      modifier.resize(points.size());
      sensor_msgs::PointCloud2Iterator<float> x(*cloud, "x"), y(*cloud, "y"),
        z(*cloud, "z"), intensity(*cloud, "intensity"), time(*cloud, "time");
      sensor_msgs::PointCloud2Iterator<uint16_t> ring(*cloud, "ring");
      for (const auto &p : points) {
        *x = p.x; *y = p.y; *z = p.z;
        *intensity = p.reflectivity;
        *ring = p.line;
        *time = p.offset_time * 1e-9f;
        ++x; ++y; ++z; ++intensity; ++time; ++ring;
      }
      pub->publish(std::move(cloud));
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
