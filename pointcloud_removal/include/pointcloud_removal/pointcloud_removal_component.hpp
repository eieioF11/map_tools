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
#define USE_OPENCV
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
  class PointCloudRemoval : public ext_rclcpp::ExtensionNode {
  public:
    PointCloudRemoval(const rclcpp::NodeOptions& options) : PointCloudRemoval("", options) {}
    PointCloudRemoval(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("pointcloud_removal_node", name_space, options), tf_buffer_(this->get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start pointcloud_removal_node");
      // get param
      std::string IN_CLOUD_TOPIC       = param<std::string>("pointcloud_removal.topic_name.in_cloud", "/in_cloud");
      std::string OUT_CLOUD_TOPIC       = param<std::string>("pointcloud_removal.topic_name.out_cloud", "/out_cloud");
      // frame
      MAP_FRAME   = param<std::string>("pointcloud_removal.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("pointcloud_removal.tf_frame.robot_frame", "base_link");
      // setup
      std::string LOG_LEVEL_STR = param<std::string>("pointcloud_removal.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("pointcloud_removal_node", LOG_LEVEL_STR);
      // param
      limit_[0] = param<double>("pointcloud_removal.limit.front", 1.0); // FRONT
      limit_[1] = param<double>("pointcloud_removal.limit.rear", -1.0); // REAR
      limit_[2] = param<double>("pointcloud_removal.limit.left", 1.0); // LEFT
      limit_[3] = param<double>("pointcloud_removal.limit.right", -1.0); // RIGHT
      logger_->info("limit: FRONT {} REAR {} LEFT {} RIGHT {}", limit_[0], limit_[1], limit_[2], limit_[3]);
      // publisher
      cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(OUT_CLOUD_TOPIC, rclcpp::QoS(10));
      // subscriber
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(IN_CLOUD_TOPIC, rclcpp::QoS(10),
                                                                            [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZ> in_cloud;
        pcl::fromROSMsg(*msg, in_cloud);
        if (in_cloud.empty()) {
          logger_->warn("cloud empty");
          return;
        }
        pcl::PointXYZ p_min, p_max;
        pcl::getMinMax3D(in_cloud, p_min, p_max);

        pcl::PointCloud<pcl::PointXYZ> out_cloud;
        out_cloud.points.reserve(in_cloud.size());
        for(const auto& p: in_cloud.points){
          // if(limit_[0] < p.x && p.x < p_max.x && p_min.x < p.x && p.x < limit_[1] &&
          //   p_min.y < p.y && p.y < limit_[2] && limit_[3] < p.y && p.y < p_max.y ){
          if(limit_[1] < p.x && p.x < limit_[0] && limit_[3] < p.y && p.y < limit_[2] ){
            continue;
          }
          out_cloud.points.push_back(p);
        }
        cloud_pub_->publish(ros2_utils::make_ros_pointcloud2(msg->header, out_cloud));
                                                                            });
    }

  private:
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // param
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    std::string AXIS;
    std::vector<double> limit_={0.0, 0.0, 0.0, 0.0};// FRONT, REAR, LEFT, RIGHT
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // subscriber
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    // publisher
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::PointCloudRemoval)
