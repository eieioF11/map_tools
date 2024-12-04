#include "cost_map/cost_map_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<map_tools::CostMap>());
  rclcpp::shutdown();
  return 0;
}