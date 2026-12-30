#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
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

  struct ScanConversionConfig {
    double angle_min       = -M_PI;
    double angle_max       = M_PI;
    double angle_increment = M_PI / 180.0;
    double scan_time       = 0.1;
    double range_min       = 0.1;
    double range_max       = 100.0;
  };

  /**
   * @brief ROS 2 composable node that projects a height-sliced 3D PointCloud2 into a 2D LaserScan.
   */
  class PointCloudToScan : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct PointCloudToScan with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit PointCloudToScan(const rclcpp::NodeOptions& options) : PointCloudToScan("", options) {}

    /**
     * @brief Construct PointCloudToScan with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    PointCloudToScan(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("pointcloud_to_scan_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start pointcloud_to_scan_node");

      const std::string laser_topic   = param<std::string>("pointcloud_to_scan.topic_name.laser", "/scan");
      const std::string cloud_topic   = param<std::string>("pointcloud_to_scan.topic_name.cloud", "/points");
      const std::string log_level_str = param<std::string>("pointcloud_to_scan.log_level", "INFO");
      logger_                         = init_logger("pointcloud_to_scan_node", log_level_str);

      use_voxelgrid_ = param<bool>("pointcloud_to_scan.filter.use_voxelgrid", false);
      voxelgrid_size_ = param<double>("pointcloud_to_scan.filter.voxelgrid_size", 0.04);
      axis_          = param<std::string>("pointcloud_to_scan.filter.height_axis", "z");
      h_max_         = param<double>("pointcloud_to_scan.filter.h_max", 1.0);
      h_min_         = param<double>("pointcloud_to_scan.filter.h_min", 0.0);

      scan_cfg_.angle_min       = param<double>("pointcloud_to_scan.angle.min", -M_PI);
      scan_cfg_.angle_max       = param<double>("pointcloud_to_scan.angle.max", M_PI);
      scan_cfg_.angle_increment = std::max(1e-4, param<double>("pointcloud_to_scan.angle.increment", M_PI / 180.0));
      scan_cfg_.scan_time       = std::max(0.0, param<double>("pointcloud_to_scan.scan_time", 0.1));
      scan_cfg_.range_min       = std::max(0.0, param<double>("pointcloud_to_scan.range.min", 0.1));
      scan_cfg_.range_max       = std::max(scan_cfg_.range_min + 1e-3, param<double>("pointcloud_to_scan.range.max", 100.0));
      if (scan_cfg_.angle_max <= scan_cfg_.angle_min) {
        logger_->warn("angle_max ({}) <= angle_min ({}); reverting to [-pi, pi]", scan_cfg_.angle_max, scan_cfg_.angle_min);
        scan_cfg_.angle_min = -M_PI;
        scan_cfg_.angle_max = M_PI;
      }

      laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(laser_topic, rclcpp::QoS(10));
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          cloud_topic, rclcpp::QoS(10), [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            pcl::PointCloud<pcl::PointXYZ> in_cloud;
            pcl::fromROSMsg(*msg, in_cloud);
            if (!in_cloud.empty()) {
              std::vector<int> mapping;
              pcl::removeNaNFromPointCloud(in_cloud, in_cloud, mapping);
              if (use_voxelgrid_ && voxelgrid_size_ > 0.0 && !in_cloud.empty()) {
                in_cloud = pcl_utils::voxelgrid_filter(in_cloud, voxelgrid_size_, voxelgrid_size_, voxelgrid_size_);
              }
              if (!in_cloud.empty()) {
                in_cloud = pcl_utils::passthrough_filter(axis_, in_cloud, h_min_, h_max_);
              }
            }
            const auto laser = convert_cloud_to_scan(in_cloud, msg->header, scan_cfg_);
            laser_pub_->publish(laser);
          });
    }

    /**
     * @brief Project a 3D point cloud onto a 2D LaserScan keeping the closest obstacle range per angular bin
     * @param cloud Input point cloud (already filtered along the height axis)
     * @param header ROS message header to copy to the output LaserScan
     * @param cfg Angular and range configuration for the output LaserScan
     * @return Populated sensor_msgs::msg::LaserScan message
     */
    static sensor_msgs::msg::LaserScan convert_cloud_to_scan(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                                                             const std_msgs::msg::Header& header, const ScanConversionConfig& cfg) {
      sensor_msgs::msg::LaserScan laser;
      laser.header          = header;
      laser.angle_min       = static_cast<float>(cfg.angle_min);
      laser.angle_max       = static_cast<float>(cfg.angle_max);
      laser.angle_increment = static_cast<float>(std::max(1e-6, cfg.angle_increment));
      laser.time_increment  = 0.0f;
      laser.scan_time       = static_cast<float>(cfg.scan_time);
      laser.range_min       = static_cast<float>(cfg.range_min);
      laser.range_max       = static_cast<float>(cfg.range_max);

      const double span = cfg.angle_max - cfg.angle_min;
      if (span <= 0.0 || cfg.angle_increment <= 0.0) {
        return laser;
      }

      const uint32_t ranges_size = static_cast<uint32_t>(std::floor(span / cfg.angle_increment)) + 1u;
      laser.ranges.assign(ranges_size, std::numeric_limits<float>::infinity());

      const double range_min_sq = cfg.range_min * cfg.range_min;
      const double range_max_sq = cfg.range_max * cfg.range_max;
      const double inv_inc      = 1.0 / cfg.angle_increment;

      for (const auto& point : cloud.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
        const double r_sq = static_cast<double>(point.x) * point.x + static_cast<double>(point.y) * point.y;
        if (r_sq < range_min_sq || r_sq > range_max_sq) continue;

        const double angle = std::atan2(static_cast<double>(point.y), static_cast<double>(point.x));
        if (angle < cfg.angle_min || angle > cfg.angle_max) continue;

        const int index = static_cast<int>(std::floor((angle - cfg.angle_min) * inv_inc));
        if (index >= 0 && index < static_cast<int>(ranges_size)) {
          const float range = static_cast<float>(std::sqrt(r_sq));
          if (range < laser.ranges[static_cast<size_t>(index)]) {
            laser.ranges[static_cast<size_t>(index)] = range;
          }
        }
      }
      return laser;
    }

  private:
    bool use_voxelgrid_    = false;
    double voxelgrid_size_ = 0.04;
    double h_max_          = 1.0;
    double h_min_          = 0.0;
    std::string axis_      = "z";
    ScanConversionConfig scan_cfg_;

    std::shared_ptr<spdlog::logger> logger_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;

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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::PointCloudToScan)
