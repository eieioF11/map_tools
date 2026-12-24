#pragma once
#include <algorithm>
#include <cctype>
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"
#include "map_loader_utils.hpp"
#define _ENABLE_ATOMIC_ALIGNMENT_FIX
using namespace std::chrono_literals;
namespace map_tools {
  class MapLoader : public ext_rclcpp::ExtensionNode {
  public:
    MapLoader(const rclcpp::NodeOptions& options) : MapLoader("", options) {}
    MapLoader(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("map_loader", name_space, options) {
      RCLCPP_INFO(this->get_logger(),"MapLoader Node Started");
      std::string map_path = param<std::string>("map_filename", "/home/aisl_ros2_ws/map_tools/map_loader/map/map.yaml");
      // setup
      std::string LOG_LEVEL_STR = param<std::string>("map_loader.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("map_loader", LOG_LEVEL_STR);
      double PUBLISH_RATE       = param<double>("map_loader.publish_rate", 1.0);
      map_loader_.set_log_level(logger_->level());
      // load map
      logger_->info("loading map");
      gmap_ = map_loader_.load_map(map_path);
      if (!gmap_) {
        logger_->error("Failed to load map file: {}", map_path);
        return;
      }
      map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::SystemDefaultsQoS());
      timer_ = this->create_wall_timer(1s * PUBLISH_RATE, [&]() {
        if (!gmap_) return;
        nav_msgs::msg::OccupancyGrid map_msg = ros2_utils::make_nav_gridmap(ros2_utils::make_header("map",rclcpp::Clock().now()), gmap_.value());
        map_pub_->publish(map_msg);
      });
    }

  private:
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // map_loader
    MapLoaderUtils map_loader_;
    // map
    std::optional<ext::GridMap> gmap_;
    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
    // Publisher
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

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
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::MapLoader)
