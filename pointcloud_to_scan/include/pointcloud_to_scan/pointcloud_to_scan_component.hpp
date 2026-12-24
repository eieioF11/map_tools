#pragma once
#include <algorithm>
#include <cctype>
#include <execution>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#define USE_PCL
#include "common_utils/common_utils.hpp"
// OpenMP
#include <omp.h>

#define _ENABLE_ATOMIC_ALIGNMENT_FIX
//******************************************************************************
// デバック関連設定
#define DEBUG_OUTPUT
//******************************************************************************
using namespace std::chrono_literals;
namespace map_tools {
  class PointCloudToScan : public ext_rclcpp::ExtensionNode {
  public:
    PointCloudToScan(const rclcpp::NodeOptions& options) : PointCloudToScan("", options) {}
    PointCloudToScan(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("pointcloud_to_scan_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start pointcloud_to_scan_node");
      // get param
      std::string LASER_TOPIC = param<std::string>("pointcloud_to_scan.topic_name.laser", "/scan");
      std::string CLOUD_TOPIC = param<std::string>("pointcloud_to_scan.topic_name.cloud", "/cloud");
      // setup
      std::string LOG_LEVEL_STR = param<std::string>("pointcloud_to_scan.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("pointcloud_to_scan_node", LOG_LEVEL_STR);
      use_voxelgrid_ = param<bool>("pointcloud_to_scan.filter.use_voxelgrid", false);
      VOXELGRID_SIZE = param<double>("pointcloud_to_scan.filter.voxelgrid_size", 0.04);
      AXIS           = param<std::string>("pointcloud_to_scan.filter.height_axis", "z");
      H_MAX          = param<double>("pointcloud_to_scan.filter.h_max", 1.0);
      H_MIN          = param<double>("pointcloud_to_scan.filter.h_min", 0.0);
      // scan params
      angle_min_       = param<double>("pointcloud_to_scan.angle.min", -M_PI);
      angle_max_       = param<double>("pointcloud_to_scan.angle.max", M_PI);
      angle_increment_ = param<double>("pointcloud_to_scan.angle.increment", M_PI / 180.0); // デフォルト1度
      scan_time_       = param<double>("pointcloud_to_scan.scan_time", 1.0 / 10.0);
      range_min_       = param<double>("pointcloud_to_scan.range.min", 0.1);
      range_max_       = param<double>("pointcloud_to_scan.range.max", 100.0);
      // publisher
      laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(LASER_TOPIC, rclcpp::QoS(10));
      // subscriber
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          CLOUD_TOPIC, rclcpp::QoS(10), [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            sensor_msgs::msg::LaserScan laser;
            pcl::PointCloud<pcl::PointXYZ> in_cloud;
            pcl::fromROSMsg(*msg, in_cloud);
            if (in_cloud.empty()) {
              logger_->warn("cloud empty");
              return;
            }
            // nan値除去
            std::vector<int> mapping;
            pcl::removeNaNFromPointCloud(in_cloud, in_cloud, mapping);
            if (use_voxelgrid_) in_cloud = pcl_utils::voxelgrid_filter(in_cloud, VOXELGRID_SIZE, VOXELGRID_SIZE, VOXELGRID_SIZE);
            in_cloud = pcl_utils::passthrough_filter(AXIS, in_cloud, H_MIN, H_MAX);
            // cloud to scan
            laser.header          = msg->header;
            laser.angle_min       = angle_min_;
            laser.angle_max       = angle_max_;
            laser.angle_increment = angle_increment_;
            laser.time_increment  = 0.0;
            laser.scan_time       = scan_time_;
            laser.range_min       = range_min_;
            laser.range_max       = range_max_;
            uint32_t ranges_size = std::ceil((laser.angle_max - laser.angle_min) / laser.angle_increment);
            laser.ranges.assign(ranges_size, std::numeric_limits<float>::infinity());
            for (const auto& point : in_cloud.points) {
              double range = std::hypot(point.x, point.y);
              if (range < range_min_ || range > range_max_) {
                continue;
              }
              double angle = std::atan2(point.y, point.x);
              if (angle < angle_min_ || angle > angle_max_) {
                continue;
              }
              int index = std::floor((angle - angle_min_) / angle_increment_);

              // 5. 最小値の更新 (最も近い障害物を記録)
              if (index >= 0 && index < static_cast<int>(ranges_size)) {
                if (range < laser.ranges[index]) {
                  laser.ranges[index] = static_cast<float>(range);
                }
              }
            }
            laser_pub_->publish(laser);
          });
    }

  private:
    bool use_voxelgrid_;
    double VOXELGRID_SIZE;
    double H_MAX;
    double H_MIN;
    std::string AXIS;
    // Scan Parameters
    double angle_min_;
    double angle_max_;
    double angle_increment_;
    double scan_time_;
    double range_min_;
    double range_max_;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // subscriber
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    // publisher
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;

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
