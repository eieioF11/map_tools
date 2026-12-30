#pragma once

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#define USE_OPENCV
#include "common_utils/common_utils.hpp"
// OpenMP
#include <omp.h>
// opencv
#include <opencv2/imgproc.hpp>

namespace map_tools {

  /**
   * @brief ROS 2 composable node that converts an OccupancyGrid into an exponentially decayed distance-field cost map.
   */
  class CostMap : public ext_rclcpp::ExtensionNode {
  public:
    static constexpr int8_t WALL_VALUE = 100;

    /**
     * @brief Construct CostMap with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit CostMap(const rclcpp::NodeOptions& options) : CostMap("", options) {}

    /**
     * @brief Construct CostMap with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    CostMap(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("cost_map_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start cost_map_node");

      const std::string map_topic      = param<std::string>("cost_map.topic_name.map", "/map");
      const std::string cost_map_topic = param<std::string>("cost_map.topic_name.cost_map", "/cost_map");
      const double publish_period      = param<double>("cost_map.publish_rate", 1.0); // [s]
      const std::string log_level_str  = param<std::string>("cost_map.log_level", "INFO");
      logger_                          = init_logger("cost_map_node", log_level_str);

      threshold_ = static_cast<double>(std::max(1, param<int>("cost_map.threshold", 20)));
      alpha_     = param<double>("cost_map.alpha", -0.2);
      beta_      = param<double>("cost_map.beta", -1.0);

      map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(cost_map_topic, rclcpp::QoS(1).transient_local().reliable());
      map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
          map_topic, rclcpp::QoS(10).reliable(), [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            const auto start_time = this->now();
            auto computed         = compute_cost_map(*msg, threshold_, alpha_, beta_);
            if (computed.data.empty()) {
              return;
            }
            const double calc_time = (this->now() - start_time).seconds();
            logger_->debug("calc_cost_map time: {:.4f} s ({}x{})", calc_time, computed.info.width, computed.info.height);
            {
              std::lock_guard<std::mutex> lock(map_mutex_);
              cost_map_msg_ = computed;
              has_cost_map_ = true;
            }
            map_pub_->publish(computed);
          });

      if (publish_period > 0.0) {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(std::max(0.05, publish_period)));
        timer_            = this->create_wall_timer(period, [this]() {
          nav_msgs::msg::OccupancyGrid msg_copy;
          {
            std::lock_guard<std::mutex> lock(map_mutex_);
            if (!has_cost_map_) return;
            msg_copy = cost_map_msg_;
          }
          msg_copy.header.stamp = this->now();
          map_pub_->publish(msg_copy);
        });
      }
    }

    /**
     * @brief Compute a distance-field cost map from an input OccupancyGrid
     * @param map Input occupancy grid (cells >= 50 treated as occupied obstacles)
     * @param threshold Maximum distance in pixels before truncation (>= 1.0)
     * @param alpha Exponential shift parameter in cost = 100 * (exp(norm_inv_dist + alpha) + beta)
     * @param beta Exponential offset parameter
     * @return Computed OccupancyGrid cost map in [0, 100], or empty grid if input is invalid
     */
    static nav_msgs::msg::OccupancyGrid compute_cost_map(const nav_msgs::msg::OccupancyGrid& map, double threshold, double alpha, double beta) {
      nav_msgs::msg::OccupancyGrid cost_map;
      const size_t expected_size = static_cast<size_t>(map.info.width) * static_cast<size_t>(map.info.height);
      if (map.info.width == 0 || map.info.height == 0 || map.data.size() < expected_size) {
        return cost_map;
      }

      cost_map.header = map.header;
      cost_map.info   = map.info;
      cost_map.data.assign(expected_size, 0);

      cv::Mat img = ros2_utils::make_cv_mat(map);
      if (img.empty()) {
        return nav_msgs::msg::OccupancyGrid{};
      }

      // Binarize: free/unknown (>50 intensity, i.e., occupancy < ~80) -> 255, obstacles -> 0
      cv::Mat binary_img;
      cv::threshold(img, binary_img, 50, 255, cv::THRESH_BINARY);

      // Compute L2 Euclidean distance transform to nearest obstacle pixel
      cv::Mat dist_img;
      cv::distanceTransform(binary_img, dist_img, cv::DIST_L2, 5);
      const double trunc_thresh = std::max(1.0, threshold);
      cv::threshold(dist_img, dist_img, trunc_thresh, 255.0, cv::THRESH_TRUNC);

      double min_val = 0.0;
      double max_val = 0.0;
      cv::minMaxLoc(dist_img, &min_val, &max_val);

      // Guard degenerate all-free (min == max > 0) or all-wall (min == max == 0) maps
      if (max_val - min_val < 1e-6) {
        const int8_t fill_val = (max_val < 1e-6) ? WALL_VALUE : 0;
        std::fill(cost_map.data.begin(), cost_map.data.end(), fill_val);
        return cost_map;
      }

      const float min_f     = static_cast<float>(min_val);
      const float max_f     = static_cast<float>(max_val);
      const float inv_span  = 1.0f / (max_f - min_f);
      const float alpha_f   = static_cast<float>(alpha);
      const float beta_f    = static_cast<float>(beta);
      const float wall_f    = static_cast<float>(WALL_VALUE);
      const uint32_t width  = cost_map.info.width;
      const uint32_t height = cost_map.info.height;

#pragma omp parallel for schedule(static)
      for (int y = 0; y < static_cast<int>(height); ++y) {
        const float* row_ptr = dist_img.ptr<float>(y);
        const size_t dst_row = static_cast<size_t>(height - 1u - static_cast<uint32_t>(y)) * static_cast<size_t>(width);
        for (uint32_t x = 0; x < width; ++x) {
          const float norm_inv = std::clamp((max_f - row_ptr[x]) * inv_span, 0.0f, 1.0f);
          const float raw_cost = wall_f * (std::exp(norm_inv + alpha_f) + beta_f);
          const float clamped  = std::clamp(raw_cost, 0.0f, wall_f);
          cost_map.data[dst_row + x] = static_cast<int8_t>(std::lround(clamped));
        }
      }
      return cost_map;
    }

  private:
    double threshold_ = 20.0;
    double alpha_     = -0.2;
    double beta_      = -1.0;

    std::shared_ptr<spdlog::logger> logger_;
    std::mutex map_mutex_;
    bool has_cost_map_ = false;
    nav_msgs::msg::OccupancyGrid cost_map_msg_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::CostMap)
