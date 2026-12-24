#pragma once
#include <algorithm>
#include <cctype>
#include <execution>
#include <iostream>
#include <laser_geometry/laser_geometry.hpp>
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
  class ScanToPointCloud : public ext_rclcpp::ExtensionNode {
  public:
    ScanToPointCloud(const rclcpp::NodeOptions& options) : ScanToPointCloud("", options) {}
    ScanToPointCloud(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("scan_to_pointcloud_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start scan_to_pointcloud_node");
      // get param
      std::string LASER_TOPIC = param<std::string>("scan_to_pointcloud.topic_name.laser", "/scan");
      std::string CLOUD_TOPIC = param<std::string>("scan_to_pointcloud.topic_name.cloud", "/cloud");
      // setup
      std::string LOG_LEVEL_STR = param<std::string>("scan_to_pointcloud.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("scan_to_pointcloud_node", LOG_LEVEL_STR);
      use_voxelgrid_ = param<bool>("scan_to_pointcloud.filter.use_voxelgrid", false);
      VOXELGRID_SIZE = param<double>("scan_to_pointcloud.filter.voxelgrid_size", 0.04);
      // publisher
      cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(CLOUD_TOPIC, rclcpp::QoS(10));
      // subscriber
      laser_sub_ =
          this->create_subscription<sensor_msgs::msg::LaserScan>(LASER_TOPIC, rclcpp::QoS(10), [&](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
            sensor_msgs::msg::PointCloud2 get_cloud;
            projector_.projectLaser(*msg, get_cloud);
            get_cloud.header = msg->header;
            pcl::PointCloud<pcl::PointXYZ> in_cloud;
            pcl::fromROSMsg(get_cloud, in_cloud);
            if (in_cloud.empty()) {
              logger_->warn("cloud empty");
              return;
            }
            // nan値除去
            std::vector<int> mapping;
            pcl::removeNaNFromPointCloud(in_cloud, in_cloud, mapping);
            if (use_voxelgrid_) in_cloud = pcl_utils::voxelgrid_filter(in_cloud, VOXELGRID_SIZE, VOXELGRID_SIZE, VOXELGRID_SIZE);
            sensor_msgs::msg::PointCloud2 out_cloud;
            pcl::toROSMsg(in_cloud, out_cloud);
            out_cloud.header = msg->header;
            cloud_pub_->publish(out_cloud);
          });
    }

  private:
    bool use_voxelgrid_;
    double VOXELGRID_SIZE;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // subscriber
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    // publisher
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    // laser
    laser_geometry::LaserProjection projector_;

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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::ScanToPointCloud)
