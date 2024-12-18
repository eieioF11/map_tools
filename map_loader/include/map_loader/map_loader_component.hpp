#pragma once
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#define USE_PCL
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
      std::string LOG_LEVEL_STR = param<std::string>("map_loader.log_level", "DEBUG"); // DEBUG, INFO, WARN, ERROR, NONE
      logger.set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      double PUBLISH_RATE       = param<double>("map_loader.publish_rate", 1.0);
      map_loader_.set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      // load map
      std::cout << logger.INFO() << "loading map" << logger.endl;
      gmap_ = map_loader_.load_map(map_path);
      if (!gmap_) {
        std::cout << logger.ERROR() << "Failed to load map file: " << map_path << logger.endl;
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
    ext::Logger logger;
    // map_loader
    MapLoaderUtils map_loader_;
    // map
    std::optional<ext::GridMap> gmap_;
    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
    // Publisher
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  };
} // namespace map_tools
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::MapLoader)
