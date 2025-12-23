#include "pointcloud_removal/pointcloud_removal_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::PointCloudRemoval>());
  rclcpp::shutdown();
  return 0;
}