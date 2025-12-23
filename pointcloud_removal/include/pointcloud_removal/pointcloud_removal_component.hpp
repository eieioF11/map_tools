#pragma once
#include <execution>
#include <iostream>
#include <laser_geometry/laser_geometry.hpp>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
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
      std::string LOG_LEVEL_STR = param<std::string>("pointcloud_removal.log_level", "DEBUG"); // DEBUG, INFO, WARN, ERROR, NONE
      logger_.set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      // param
      limit_[0] = param<double>("pointcloud_removal.limit.front", 1.0); // FRONT
      limit_[1] = param<double>("pointcloud_removal.limit.rear", -1.0); // REAR
      limit_[2] = param<double>("pointcloud_removal.limit.left", 1.0); // LEFT
      limit_[3] = param<double>("pointcloud_removal.limit.right", -1.0); // RIGHT
      logger_.INFO() << "limit: FRONT " << limit_[0] << " REAR " << limit_[1] << " LEFT " << limit_[2] << " RIGHT " << limit_[3] << logger_.endl;                                          
      // publisher
      cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(OUT_CLOUD_TOPIC, rclcpp::QoS(10));
      // subscriber
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(IN_CLOUD_TOPIC, rclcpp::QoS(10),
                                                                            [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZ> in_cloud;
        pcl::fromROSMsg(*msg, in_cloud);
        if (in_cloud.empty()) {
          logger_.WARN() << "cloud empty" << logger_.endl;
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
    ext::Logger logger_;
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

  };
} // namespace map_tools
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::PointCloudRemoval)
