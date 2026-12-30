#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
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

  /**
   * @brief ROS 2 composable node that projects live and buffered 3D point clouds into 2D OccupancyGrid maps.
   */
  class PointCloudToGrid : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct PointCloudToGrid with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit PointCloudToGrid(const rclcpp::NodeOptions& options) : PointCloudToGrid("", options) {}

    /**
     * @brief Construct PointCloudToGrid with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    PointCloudToGrid(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("pointcloud_to_grid_node", name_space, options), tf_buffer_(this->get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start pointcloud_to_grid_node");

      const std::string map_topic         = param<std::string>("pointcloud_to_grid.topic_name.map", "/map");
      const std::string storage_map_topic = param<std::string>("pointcloud_to_grid.topic_name.storage_map", "/storage_map");
      const std::string cloud_topic       = param<std::string>("pointcloud_to_grid.topic_name.cloud", "/points");

      map_frame_   = param<std::string>("pointcloud_to_grid.tf_frame.map_frame", "map");
      robot_frame_ = param<std::string>("pointcloud_to_grid.tf_frame.robot_frame", "base_link");

      smap_publish_period_            = param<double>("pointcloud_to_grid.storage_map.publish_rate", 1.0); // [s]
      const std::string log_level_str = param<std::string>("pointcloud_to_grid.log_level", "INFO");
      logger_                         = init_logger("pointcloud_to_grid_node", log_level_str);

      const size_t map_que_size = static_cast<size_t>(std::max(1, param<int>("pointcloud_to_grid.storage_map.que_size", 5)));
      cloud_que_.set_queue_size(map_que_size);

      add_cell_       = param<bool>("pointcloud_to_grid.add_cell", false);
      voxelgrid_size_ = param<double>("pointcloud_to_grid.filter.voxelgrid_size", 0.04);
      axis_           = param<std::string>("pointcloud_to_grid.filter.height_axis", "z");
      h_max_          = param<double>("pointcloud_to_grid.filter.h_max", 1.0);
      h_min_          = param<double>("pointcloud_to_grid.filter.h_min", 0.0);

      const double resolution = std::max(0.01, param<double>("pointcloud_to_grid.grid_map_info.resolution", 0.25));
      width_                  = std::max(resolution, param<double>("pointcloud_to_grid.grid_map_info.width", 25.0));
      height_                 = std::max(resolution, param<double>("pointcloud_to_grid.grid_map_info.height", 25.0));

      gmap_.info.resolution = resolution;
      gmap_.info.width      = static_cast<uint32_t>(std::lround(width_ / resolution));
      gmap_.info.height     = static_cast<uint32_t>(std::lround(height_ / resolution));
      gmap_.info.origin.x() = -0.5 * width_;
      gmap_.info.origin.y() = -0.5 * height_;
      gmap_.info.origin.z() = 0.0; // yaw [rad]
      gmap_.resize(gmap_.info.width, gmap_.info.height);
      storage_map_.info = gmap_.info;
      storage_map_.resize(storage_map_.info.width, storage_map_.info.height);

      map_pub_         = this->create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, rclcpp::QoS(10).reliable());
      storage_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(storage_map_topic, rclcpp::QoS(10).reliable());
      debug_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("pointcloud_to_grid/debug_points", rclcpp::QoS(10));

      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          cloud_topic, rclcpp::QoS(10), [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { make_grid_map(*msg); });

      if (smap_publish_period_ > 0.0) {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(std::max(0.05, smap_publish_period_)));
        timer_            = this->create_wall_timer(period, [this]() { publish_storage_map(); });
      }
    }

    /**
     * @brief Project a 3D point cloud in map coordinates onto a 2D occupancy grid
     * @param info Grid dimensions, resolution, and origin metadata
     * @param cloud Input 3D point cloud in the map frame
     * @param add_cell If true, also mark 8-connected neighbor cells around each occupied cell
     * @return Populated ext::GridMap with occupied cells set to GridMap::WALL_VALUE
     */
    static ext::GridMap pc_to_grid(const ext::map_info_t& info, const pcl::PointCloud<pcl::PointXYZ>& cloud, bool add_cell) {
      static constexpr std::array<std::pair<int, int>, 8> kNeighbors = {{{1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, 1}, {-1, -1}, {1, -1}}};

      ext::GridMap gmap;
      gmap.info = info;
      gmap.resize(gmap.info.width, gmap.info.height);
      std::fill(gmap.data.begin(), gmap.data.end(), static_cast<int8_t>(0));

      for (const auto& point : cloud.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
        const Eigen::Vector2d p = gmap.get_grid_pos(point.x, point.y);
        const int gx            = static_cast<int>(std::llround(p.x()));
        const int gy            = static_cast<int>(std::llround(p.y()));
        if (!gmap.is_contain(gx, gy)) continue;

        gmap(gx, gy) = ext::GridMap::WALL_VALUE;
        if (add_cell) {
          for (const auto& [dx, dy] : kNeighbors) {
            const int nx = gx + dx;
            const int ny = gy + dy;
            if (gmap.is_contain(nx, ny)) {
              gmap(nx, ny) = ext::GridMap::WALL_VALUE;
            }
          }
        }
      }
      return gmap;
    }

  private:
    bool add_cell_               = false;
    double smap_publish_period_  = 1.0;
    double voxelgrid_size_       = 0.04;
    double h_max_                = 1.0;
    double h_min_                = 0.0;
    double width_                = 25.0;
    double height_               = 25.0;

    std::shared_ptr<spdlog::logger> logger_;
    std::string map_frame_   = "map";
    std::string robot_frame_ = "base_link";
    std::string axis_        = "z";

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr storage_map_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_cloud_pub_;

    std::mutex data_mutex_;
    bool has_cloud_ = false;
    ext::GridMap gmap_;
    rclcpp::Time get_cloud_time_{0, 0, RCL_ROS_TIME};
    ext::queue<pcl::PointCloud<pcl::PointXYZ>> cloud_que_;
    ext::GridMap storage_map_;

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

    /**
     * @brief Merge buffered recent clouds and publish the aggregated storage occupancy grid
     */
    void publish_storage_map() {
      pcl::PointCloud<pcl::PointXYZ> sum_cloud;
      ext::map_info_t info;
      rclcpp::Time stamp;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!has_cloud_) return;
        size_t total_pts = 0;
        for (const auto& map_cloud : cloud_que_) {
          total_pts += map_cloud.size();
        }
        sum_cloud.points.reserve(total_pts);
        for (const auto& map_cloud : cloud_que_) {
          sum_cloud.points.insert(sum_cloud.points.end(), map_cloud.points.begin(), map_cloud.points.end());
        }
        sum_cloud.width    = static_cast<uint32_t>(sum_cloud.points.size());
        sum_cloud.height   = 1;
        sum_cloud.is_dense = true;
        info               = storage_map_.info;
        stamp              = get_cloud_time_;
      }

      if (debug_cloud_pub_->get_subscription_count() > 0) {
        debug_cloud_pub_->publish(ros2_utils::make_ros_pointcloud2(ros2_utils::make_header(map_frame_, stamp), sum_cloud));
      }
      ext::GridMap merged_map = pc_to_grid(info, sum_cloud, add_cell_);
      storage_map_pub_->publish(ros2_utils::make_nav_gridmap(ros2_utils::make_header(map_frame_, stamp), merged_map));
    }

    /**
     * @brief Filter, transform, and rasterize an incoming PointCloud2 into the live occupancy grid
     * @param get_cloud Incoming PointCloud2 message
     */
    void make_grid_map(const sensor_msgs::msg::PointCloud2& get_cloud) {
      using namespace common_utils;
      const auto start_time = this->now();

      if (!tf_buffer_.canTransform(map_frame_, get_cloud.header.frame_id, get_cloud.header.stamp, tf2::durationFromSec(0.5))) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "%s -> %s cannot transform", map_frame_.c_str(),
                             get_cloud.header.frame_id.c_str());
        return;
      }
      if (!tf_buffer_.canTransform(map_frame_, robot_frame_, rclcpp::Time(0), tf2::durationFromSec(0.5))) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "%s -> %s cannot transform", map_frame_.c_str(), robot_frame_.c_str());
        return;
      }

      const auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, robot_frame_, map_frame_);
      if (!map_to_base_link) {
        return;
      }

      pcl::PointCloud<pcl::PointXYZ> in_cloud;
      pcl::fromROSMsg(get_cloud, in_cloud);
      if (!in_cloud.empty()) {
        std::vector<int> mapping;
        pcl::removeNaNFromPointCloud(in_cloud, in_cloud, mapping);
        if (voxelgrid_size_ > 0.0 && !in_cloud.empty()) {
          in_cloud = pcl_utils::voxelgrid_filter(in_cloud, voxelgrid_size_, voxelgrid_size_, voxelgrid_size_);
        }
        if (!in_cloud.empty()) {
          in_cloud = pcl_utils::passthrough_filter(axis_, in_cloud, h_min_, h_max_);
        }
      }

      pcl::PointCloud<pcl::PointXYZ> transformed;
      if (!in_cloud.empty()) {
        const auto trans_cloud = ros2_utils::transform_pcl_pointcloud(tf_buffer_, get_cloud.header.frame_id, map_frame_, in_cloud);
        if (!trans_cloud) {
          logger_->error("Failed to transform point cloud from {} to {}", get_cloud.header.frame_id, map_frame_);
          return;
        }
        transformed = trans_cloud.value();
      }

      ext::map_info_t live_info;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        const auto& tf        = map_to_base_link.value().transform;
        gmap_.info.origin.x() = tf.translation.x - 0.5 * width_;
        gmap_.info.origin.y() = tf.translation.y - 0.5 * height_;
        gmap_.info.origin.z() = 0.0; // yaw [rad]
        storage_map_.info     = gmap_.info;
        live_info             = gmap_.info;
        cloud_que_.push_limit(transformed);
        get_cloud_time_ = get_cloud.header.stamp;
        has_cloud_      = true;
      }

      ext::GridMap live_map = pc_to_grid(live_info, transformed, add_cell_);
      map_pub_->publish(ros2_utils::make_nav_gridmap(ros2_utils::make_header(map_frame_, get_cloud.header.stamp), live_map));

      const double proc_ms = unit_cast<unit::time::s, unit::time::ms>((this->now() - start_time).seconds());
      logger_->debug("proc_time: {:.2f} [ms]", proc_ms);
    }
  };

} // namespace map_tools

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::PointCloudToGrid)
