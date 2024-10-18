#include <rclcpp/rclcpp.hpp>
#include "pointcloud_to_grid/pointcloud_to_grid_component.hpp"

int main(int argc, char * argv[]){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::PointCloudToGrid>());
  rclcpp::shutdown();
  return 0;
}