#include <algorithm>
#include <iostream>

#include "cost_map/cost_map_component.hpp"

namespace {

  int g_failures = 0;

  void check(bool cond, const char* msg) {
    if (!cond) {
      std::cerr << "[FAIL] " << msg << "\n";
      ++g_failures;
    }
  }

  nav_msgs::msg::OccupancyGrid make_grid(uint32_t w, uint32_t h, int8_t fill) {
    nav_msgs::msg::OccupancyGrid g;
    g.info.width      = w;
    g.info.height     = h;
    g.info.resolution = 0.1f;
    g.data.assign(static_cast<size_t>(w) * h, fill);
    return g;
  }

} // namespace

int main() {
  // 1. Center obstacle distance decay
  {
    auto g = make_grid(21, 21, 0);
    g.data[10 * 21 + 10] = 100; // obstacle at center (10, 10)
    const auto cm = map_tools::CostMap::compute_cost_map(g, 10.0, -0.2, -1.0);
    check(cm.data.size() == g.data.size(), "CostMap output size must match input");
    const int8_t c_obs  = cm.data[10 * 21 + 10];
    const int8_t c_near = cm.data[10 * 21 + 12];
    const int8_t c_far  = cm.data[10 * 21 + 20];
    check(c_obs == 100, "Obstacle cell cost must be 100");
    check(c_near < c_obs && c_near > c_far, "Cost must decay monotonically with distance from obstacle");
    check(c_far == 0, "Far cell beyond truncation threshold must have 0 cost");
    const bool in_range = std::all_of(cm.data.begin(), cm.data.end(), [](int8_t v) { return v >= 0 && v <= 100; });
    check(in_range, "All cost values must be clamped within [0, 100]");
  }

  // 2. All-free map (zero obstacles -> previously NaN via 0/0)
  {
    auto g = make_grid(10, 10, 0);
    const auto cm = map_tools::CostMap::compute_cost_map(g, 20.0, -0.2, -1.0);
    check(cm.data.size() == 100, "All-free cost map must preserve size");
    const bool all_zero = std::all_of(cm.data.begin(), cm.data.end(), [](int8_t v) { return v == 0; });
    check(all_zero, "All-free map must produce all-zero cost map without NaN");
  }

  // 3. All-wall map (previously NaN via 0/0)
  {
    auto g = make_grid(10, 10, 100);
    const auto cm = map_tools::CostMap::compute_cost_map(g, 20.0, -0.2, -1.0);
    const bool all_wall = std::all_of(cm.data.begin(), cm.data.end(), [](int8_t v) { return v == 100; });
    check(all_wall, "All-wall map must produce all-100 cost map without NaN");
  }

  // 4. Empty map
  {
    nav_msgs::msg::OccupancyGrid empty;
    const auto cm = map_tools::CostMap::compute_cost_map(empty, 20.0, -0.2, -1.0);
    check(cm.data.empty(), "Empty input map must return empty cost map");
  }

  if (g_failures > 0) {
    std::cerr << "test_cost_map FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_cost_map PASSED\n";
  return 0;
}
