#pragma once

#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"
#include "map_loader/map_loader_utils.hpp"

namespace map_tools {

  /**
   * @brief ROS 2 composable node that loads a static 2D map from YAML/PGM and publishes it as OccupancyGrid.
   */
  class MapLoader : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct MapLoader with the given ROS 2 node options
     * @param options ROS 2 node options
     */
    explicit MapLoader(const rclcpp::NodeOptions& options) : MapLoader("", options) {}

    /**
     * @brief Construct MapLoader with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    MapLoader(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("map_loader", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "MapLoader Node Started");

      std::string default_map_path = "map/map.yaml";
      try {
        default_map_path = ament_index_cpp::get_package_share_directory("map_loader") + "/map/map.yaml";
      } catch (const std::exception&) {
        // Fallback to relative path when package share directory is unavailable
      }

      const std::string map_path      = param<std::string>("map_filename", default_map_path);
      const std::string map_topic     = param<std::string>("map_loader.topic_name.map", "/map");
      map_frame_                      = param<std::string>("map_loader.tf_frame.map_frame", "map");
      const std::string log_level_str = param<std::string>("map_loader.log_level", "INFO");
      const double publish_period     = param<double>("map_loader.publish_rate", 1.0); // [s]

      logger_ = init_logger("map_loader", log_level_str);
      map_loader_.set_log_level(logger_->level());

      logger_->info("Loading map: {}", map_path);
      gmap_ = map_loader_.load_map(map_path);
      if (!gmap_) {
        logger_->error("Failed to load map file: {}", map_path);
        return;
      }

      cached_map_msg_ = ros2_utils::make_nav_gridmap(ros2_utils::make_header(map_frame_, this->now()), gmap_.value());
      map_pub_        = this->create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, rclcpp::QoS(1).transient_local().reliable());
      map_pub_->publish(cached_map_msg_);

      if (publish_period > 0.0) {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(std::max(0.05, publish_period)));
        timer_            = this->create_wall_timer(period, [this]() {
          cached_map_msg_.header.stamp = this->now();
          map_pub_->publish(cached_map_msg_);
        });
      }
    }

  private:
    std::shared_ptr<spdlog::logger> logger_;
    MapLoaderUtils map_loader_;
    std::string map_frame_ = "map";
    std::optional<ext::GridMap> gmap_;
    nav_msgs::msg::OccupancyGrid cached_map_msg_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    /**
     * @brief Parse a case-insensitive log level string into a spdlog level enum
     * @param level_str Log level name string (e.g., TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE)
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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::MapLoader)
