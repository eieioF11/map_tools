#include "map_loader/map_loader_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::MapLoader>());
  rclcpp::shutdown();
  return 0;
}