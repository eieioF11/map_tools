#include <rclcpp/rclcpp.hpp>
#include "scan_to_pointcloud/scan_to_pointcloud_component.hpp"

int main(int argc, char * argv[]){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::ScanToPointCloud>());
  rclcpp::shutdown();
  return 0;
}