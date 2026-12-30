#include <iostream>
#include <limits>

#include "pointcloud_removal/pointcloud_removal_component.hpp"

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
  pcl::PointCloud<pcl::PointXYZ> in;
  in.points.emplace_back(0.0f, 0.0f, 0.2f);                                        // inside XY & inside Z
  in.points.emplace_back(0.0f, 0.0f, 2.5f);                                        // inside XY, above Z box
  in.points.emplace_back(2.0f, 0.0f, 0.2f);                                        // outside XY
  in.points.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);     // NaN

  // 1. Default infinite Z -> removes both points inside XY box and NaN, keeps (2, 0, 0.2)
  {
    map_tools::RemovalBox box;
    box.x_min = -0.5;
    box.x_max = 0.5;
    box.y_min = -0.5;
    box.y_max = 0.5;
    const auto out = map_tools::PointCloudRemoval::filter_box(in, box);
    check(out.size() == 1 && out.width == 1 && out.height == 1 && out.is_dense, "Default Z box must keep only 1 outside point");
    check(out.points[0].x == 2.0f, "Kept point must be (2, 0, 0.2)");
  }

  // 2. Bounded Z [0.0, 1.0] -> preserves ceiling point (0, 0, 2.5) and outside point (2, 0, 0.2)
  {
    map_tools::RemovalBox box;
    box.x_min = -0.5;
    box.x_max = 0.5;
    box.y_min = -0.5;
    box.y_max = 0.5;
    box.z_min = 0.0;
    box.z_max = 1.0;
    const auto out = map_tools::PointCloudRemoval::filter_box(in, box);
    check(out.size() == 2, "Z-bounded box must keep ceiling point and outside point");
  }

  if (g_failures > 0) {
    std::cerr << "test_pointcloud_removal FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_pointcloud_removal PASSED\n";
  return 0;
}
