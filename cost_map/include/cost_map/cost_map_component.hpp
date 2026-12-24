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
#define USE_OPENCV
#include "common_utils/common_utils.hpp"
// OpenMP
#include <omp.h>
// opencv
#include "cv_bridge/cv_bridge.hpp"
#include <opencv2/opencv.hpp>

#define _ENABLE_ATOMIC_ALIGNMENT_FIX
//******************************************************************************
// デバック関連設定
#define DEBUG_OUTPUT
//******************************************************************************
using namespace std::chrono_literals;
namespace map_tools {

  class CostMap : public ext_rclcpp::ExtensionNode {
  public:
    CostMap(const rclcpp::NodeOptions& options) : CostMap("", options) {}
    CostMap(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("cost_map_node", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "start cost_map_node");
      // get param
      std::string MAP_TOPIC      = param<std::string>("cost_map.topic_name.map", "/map");
      std::string COST_MAP_TOPIC = param<std::string>("cost_map.topic_name.cost_map", "/cost_map");
      // setup
      double PUBLISH_RATE       = param<double>("cost_map.publish_rate", 1.0);
      std::string LOG_LEVEL_STR = param<std::string>("cost_map.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("cost_map_node", LOG_LEVEL_STR);
      // setup
      THRESHOLD = param<int>("cost_map.threshold", 20);
      ALPHA     = param<double>("cost_map.alpha", -0.2);
      BETA      = param<double>("cost_map.beta", -1.0);
      // init
      // publisher
      map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(COST_MAP_TOPIC, rclcpp::QoS(10).reliable());
      // subscriber
      map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10), [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { cost_map_msg_ = calc_cost_map(*msg); });
      timer_ = this->create_wall_timer(1s * PUBLISH_RATE, [&]() { map_pub_->publish(cost_map_msg_); });
    }

  private:
    static constexpr int8_t WALL_VALUE = 100;
    uint8_t THRESHOLD                  = 20;
    double ALPHA                       = -0.2;
    double BETA                        = -0.1;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    // publisher
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    // map
    nav_msgs::msg::OccupancyGrid cost_map_msg_;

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

    nav_msgs::msg::OccupancyGrid calc_cost_map(const nav_msgs::msg::OccupancyGrid& map) {
      nav_msgs::msg::OccupancyGrid cost_map;
      logger_->debug("calc cost  map start!");
      auto start_time = rclcpp::Clock().now();
      cost_map.header = map.header;
      cost_map.info   = map.info;
      cost_map.data.resize(cost_map.info.width * cost_map.info.height);
      cv::Mat img = ros2_utils::make_cv_mat(map);
      cv::Mat filtering_img, convert_img;
      // 二値化
      cv::threshold(img, img, 50, 255, cv::THRESH_BINARY); // unknown 0
      // 距離場計算
      cv::distanceTransform(img, filtering_img, CV_DIST_L2, 5); // ユークリッド距離
      cv::threshold(filtering_img, filtering_img, THRESHOLD, 255, cv::THRESH_TRUNC);
      filtering_img.convertTo(convert_img, CV_32FC1, 1.0);
      double min, max;
      cv::Point min_p, max_p;
      cv::minMaxLoc(convert_img, &min, &max, &min_p, &max_p);
      logger_->debug("min:{} max:{}", min, max);
      logger_->debug("alpha:{} beta:{}", ALPHA, BETA);
#pragma omp parallel for
      for (size_t y = 0; y < cost_map.info.height; y++) {
        for (size_t x = 0; x < cost_map.info.width; x++) {
          float val   = common_utils::transform_range<float>(max - convert_img.at<float>(y, x), min, max, 0.0f, 1.0f);
          float pixel = static_cast<float>(CostMap::WALL_VALUE) * (std::exp(val + static_cast<float>(ALPHA)) + static_cast<float>(BETA));
          if (pixel >= (float)CostMap::WALL_VALUE) pixel = (float)CostMap::WALL_VALUE;
          if (pixel < 0.0) pixel = 0.0;
          cost_map.data[cost_map.info.width * (cost_map.info.height - y - 1) + x] = static_cast<int8_t>(pixel);
        }
      }
      double calc_time = (rclcpp::Clock().now() - start_time).seconds();
      logger_->debug("calc_time:{}", calc_time);
      logger_->debug("calc distance map end!");
      return cost_map;
    }
  };

} // namespace map_tools
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(map_tools::CostMap)
