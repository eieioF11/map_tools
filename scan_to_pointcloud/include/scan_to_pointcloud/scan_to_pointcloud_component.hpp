#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#define USE_PCL
#include "common_utils/common_utils.hpp"

namespace map_tools {

  /**
   * @brief ROS 2 composable node that converts 2D LaserScan messages into 3D PointCloud2 messages.
   */
  class ScanToPointCloud : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct ScanToPointCloud with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit ScanToPointCloud(const rclcpp::NodeOptions& options) : ScanToPointCloud("", options) {}

    /**
     * @brief Construct ScanToPointCloud with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    ScanToPointCloud(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("scan_to_pointcloud_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start scan_to_pointcloud_node");

      const std::string laser_topic   = param<std::string>("scan_to_pointcloud.topic_name.laser", "/scan");
      const std::string cloud_topic   = param<std::string>("scan_to_pointcloud.topic_name.cloud", "/points");
      const std::string log_level_str = param<std::string>("scan_to_pointcloud.log_level", "INFO");
      logger_                         = init_logger("scan_to_pointcloud_node", log_level_str);

      use_voxelgrid_  = param<bool>("scan_to_pointcloud.filter.use_voxelgrid", false);
      voxelgrid_size_ = param<double>("scan_to_pointcloud.filter.voxelgrid_size", 0.04);

      cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, rclcpp::QoS(10));
      laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
          laser_topic, rclcpp::QoS(10), [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
            pcl::PointCloud<pcl::PointXYZ> cloud = project_scan_to_cloud(*msg, use_voxelgrid_, voxelgrid_size_);
            sensor_msgs::msg::PointCloud2 out_cloud;
            pcl::toROSMsg(cloud, out_cloud);
            out_cloud.header = msg->header;
            cloud_pub_->publish(out_cloud);
          });
    }

    /**
     * @brief Project valid finite rays of a LaserScan into a PCL PointXYZ cloud with optional voxel downsampling
     * @param scan Input 2D LaserScan message
     * @param use_voxelgrid If true, apply PCL voxel grid downsampling when voxelgrid_size > 0
     * @param voxelgrid_size Voxel leaf size in meters
     * @return Projected 3D point cloud (z = 0) in the scan sensor frame
     */
    static pcl::PointCloud<pcl::PointXYZ> project_scan_to_cloud(const sensor_msgs::msg::LaserScan& scan, bool use_voxelgrid = false,
                                                                double voxelgrid_size = 0.04) {
      pcl::PointCloud<pcl::PointXYZ> cloud;
      cloud.points.reserve(scan.ranges.size());

      const double r_min = static_cast<double>(scan.range_min);
      const double r_max = static_cast<double>(scan.range_max);
      for (size_t i = 0; i < scan.ranges.size(); ++i) {
        const float r = scan.ranges[i];
        if (!std::isfinite(r)) continue;
        if (static_cast<double>(r) < r_min || static_cast<double>(r) > r_max) continue;
        const double angle = static_cast<double>(scan.angle_min) + static_cast<double>(i) * static_cast<double>(scan.angle_increment);
        cloud.points.emplace_back(static_cast<float>(r * std::cos(angle)), static_cast<float>(r * std::sin(angle)), 0.0f);
      }
      cloud.width    = static_cast<uint32_t>(cloud.points.size());
      cloud.height   = 1;
      cloud.is_dense = true;

      if (use_voxelgrid && voxelgrid_size > 0.0 && !cloud.empty()) {
        cloud = pcl_utils::voxelgrid_filter(cloud, voxelgrid_size, voxelgrid_size, voxelgrid_size);
      }
      return cloud;
    }

  private:
    bool use_voxelgrid_    = false;
    double voxelgrid_size_ = 0.04;

    std::shared_ptr<spdlog::logger> logger_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

    /**
     * @brief Parse a case-insensitive log level string into a spdlog level enum
     * @param level_str Log level name string
     * @return Corresponding spdlog::level::level_enum value
     */
    static spdlog::level::level_enum parse_log_level(std::string level_str) {
      std::transform(level_str.begin(), level_str.end(), level_str.begin(),
                     [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
      if (level_str == "TRACE") return spdlog::level::trace;
      if (level_str == "DEBUG") return spdlog::level::debug;
      if (level_str == "INFO") return spdlog::level::info;
      if (level_str == "WARN" || level_str == "WARNING") return spdlog::level::warn;
      if (level_str == "ERROR" || level_str == "ERR") return spdlog::level::err;
      if (level_str == "CRITICAL") return spdlog::level::critical;
      if (level_str == "NONE" || level_str == "OFF") return spdlog::level::off;
      return spdlog::level::info;
    }

    /**
     * @brief Retrieve or create a named spdlog console logger with the requested level
     * @param name Logger name
     * @param level_str Log level name string
     * @return Shared pointer to the configured spdlog logger
     */
    static std::shared_ptr<spdlog::logger> init_logger(const std::string& name, const std::string& level_str) {
      auto logger = spdlog::get(name);
      if (!logger) {
        logger = spdlog::stdout_color_mt(name);
      }
      logger->set_level(parse_log_level(level_str));
      return logger;
    }
  };

} // namespace map_tools

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::ScanToPointCloud)
