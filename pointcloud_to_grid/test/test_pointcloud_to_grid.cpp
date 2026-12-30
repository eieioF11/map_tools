#include <iostream>
#include <limits>

#include "pointcloud_to_grid/pointcloud_to_grid_component.hpp"

namespace {

  int g_failures = 0;

  void check(bool cond, const char* msg) {
    if (!cond) {
      std::cerr << "[FAIL] " << msg << "\n";
      ++g_failures;
    }
  }

} // namespace

int main() {
  ext::map_info_t info;
  info.resolution = 0.5;
  info.width      = 20;
  info.height     = 20;
  info.origin     = Eigen::Vector3d(-5.0, -5.0, 0.0);

  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.points.emplace_back(0.0f, 0.0f, 0.5f);                                          // grid (10, 10)
  cloud.points.emplace_back(100.0f, 100.0f, 0.5f);                                      // out-of-bounds
  cloud.points.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);       // NaN

  // 1. add_cell = false -> exactly 1 cell marked
  {
    const auto gmap = map_tools::PointCloudToGrid::pc_to_grid(info, cloud, false);
    check(gmap.at(10, 10) == ext::GridMap::WALL_VALUE, "Center point must mark cell (10, 10)");
    check(gmap.at(11, 10) == 0 && gmap.at(9, 10) == 0, "Neighbor cells must remain 0 when add_cell=false");
  }

  // 2. add_cell = true -> center + 8 neighbors marked
  {
    const auto gmap = map_tools::PointCloudToGrid::pc_to_grid(info, cloud, true);
    int wall_count  = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (gmap.at(10 + dx, 10 + dy) == ext::GridMap::WALL_VALUE) ++wall_count;
      }
    }
    check(wall_count == 9, "add_cell=true must mark center cell and all 8 neighbors (9 cells)");
    check(gmap.at(12, 10) == 0, "Cells at distance 2 must remain 0");
  }

  if (g_failures > 0) {
    std::cerr << "test_pointcloud_to_grid FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_pointcloud_to_grid PASSED\n";
  return 0;
}
