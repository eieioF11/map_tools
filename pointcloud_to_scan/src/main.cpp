#include "pointcloud_to_scan/pointcloud_to_scan_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::PointCloudToScan>());
  rclcpp::shutdown();
  return 0;
}