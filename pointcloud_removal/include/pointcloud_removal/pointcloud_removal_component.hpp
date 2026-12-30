#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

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

  struct RemovalBox {
    double x_min = -1.0; // rear
    double x_max = 1.0;  // front
    double y_min = -1.0; // right
    double y_max = 1.0;  // left
    double z_min = -std::numeric_limits<double>::infinity();
    double z_max = std::numeric_limits<double>::infinity();
  };

  /**
   * @brief ROS 2 composable node that removes points inside an axis-aligned 3D crop box (e.g. robot self-returns).
   */
  class PointCloudRemoval : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct PointCloudRemoval with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit PointCloudRemoval(const rclcpp::NodeOptions& options) : PointCloudRemoval("", options) {}

    /**
     * @brief Construct PointCloudRemoval with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    PointCloudRemoval(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("pointcloud_removal_node", name_space, options), tf_buffer_(this->get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start pointcloud_removal_node");

      const std::string in_cloud_topic  = param<std::string>("pointcloud_removal.topic_name.in_cloud", "/in_cloud");
      const std::string out_cloud_topic = param<std::string>("pointcloud_removal.topic_name.out_cloud", "/out_cloud");
      robot_frame_                      = param<std::string>("pointcloud_removal.tf_frame.robot_frame", "base_link");
      use_tf_transform_                 = param<bool>("pointcloud_removal.use_tf_transform", false);

      const std::string log_level_str = param<std::string>("pointcloud_removal.log_level", "INFO");
      logger_                         = init_logger("pointcloud_removal_node", log_level_str);

      box_.x_max = param<double>("pointcloud_removal.limit.front", 1.0);
      box_.x_min = param<double>("pointcloud_removal.limit.rear", -1.0);
      box_.y_max = param<double>("pointcloud_removal.limit.left", 1.0);
      box_.y_min = param<double>("pointcloud_removal.limit.right", -1.0);
      box_.z_min = param<double>("pointcloud_removal.limit.bottom", -std::numeric_limits<double>::infinity());
      box_.z_max = param<double>("pointcloud_removal.limit.top", std::numeric_limits<double>::infinity());
      logger_->info("Removal box: X=[{}, {}], Y=[{}, {}], Z=[{}, {}]", box_.x_min, box_.x_max, box_.y_min, box_.y_max, box_.z_min, box_.z_max);

      cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(out_cloud_topic, rclcpp::QoS(10));
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          in_cloud_topic, rclcpp::QoS(10), [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            pcl::PointCloud<pcl::PointXYZ> in_cloud;
            pcl::fromROSMsg(*msg, in_cloud);

            std_msgs::msg::Header out_header = msg->header;
            if (use_tf_transform_ && !msg->header.frame_id.empty() && msg->header.frame_id != robot_frame_ && !in_cloud.empty()) {
              const auto transformed = ros2_utils::transform_pcl_pointcloud(tf_buffer_, msg->header.frame_id, robot_frame_, in_cloud);
              if (!transformed) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Cannot transform cloud from %s to %s",
                                     msg->header.frame_id.c_str(), robot_frame_.c_str());
                return;
              }
              in_cloud            = transformed.value();
              out_header.frame_id = robot_frame_;
            }

            const pcl::PointCloud<pcl::PointXYZ> out_cloud = filter_box(in_cloud, box_);
            cloud_pub_->publish(ros2_utils::make_ros_pointcloud2(out_header, out_cloud));
          });
    }

    /**
     * @brief Filter out non-finite points and points lying strictly inside the specified RemovalBox
     * @param in_cloud Input PCL point cloud
     * @param box Axis-aligned 3D removal box bounds
     * @return Filtered point cloud containing only finite points outside the box
     */
    static pcl::PointCloud<pcl::PointXYZ> filter_box(const pcl::PointCloud<pcl::PointXYZ>& in_cloud, const RemovalBox& box) {
      pcl::PointCloud<pcl::PointXYZ> out_cloud;
      out_cloud.points.reserve(in_cloud.size());
      for (const auto& p : in_cloud.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          continue;
        }
        const bool inside_x = (box.x_min < p.x && p.x < box.x_max);
        const bool inside_y = (box.y_min < p.y && p.y < box.y_max);
        const bool inside_z = (box.z_min < p.z && p.z < box.z_max);
        if (inside_x && inside_y && inside_z) {
          continue;
        }
        out_cloud.points.push_back(p);
      }
      out_cloud.width    = static_cast<uint32_t>(out_cloud.points.size());
      out_cloud.height   = 1;
      out_cloud.is_dense = true;
      return out_cloud;
    }

  private:
    std::shared_ptr<spdlog::logger> logger_;
    std::string robot_frame_ = "base_link";
    bool use_tf_transform_   = false;
    RemovalBox box_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::PointCloudRemoval)
