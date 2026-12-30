#include <cmath>
#include <iostream>
#include <limits>

#include "scan_to_pointcloud/scan_to_pointcloud_component.hpp"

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
  sensor_msgs::msg::LaserScan scan;
  scan.angle_min       = 0.0f;
  scan.angle_increment = static_cast<float>(M_PI / 2.0);
  scan.range_min       = 0.2f;
  scan.range_max       = 10.0f;
  scan.ranges          = {
      2.0f,                                     // (2, 0, 0)
      3.0f,                                     // (0, 3, 0)
      std::numeric_limits<float>::infinity(),   // skipped
      std::numeric_limits<float>::quiet_NaN(),  // skipped
      0.05f,                                    // below range_min -> skipped
      15.0f,                                    // above range_max -> skipped
  };

  const auto cloud = map_tools::ScanToPointCloud::project_scan_to_cloud(scan, false, 0.04);
  check(cloud.size() == 2 && cloud.is_dense, "Exactly 2 valid finite rays must be projected");
  if (cloud.size() == 2) {
    check(std::abs(cloud.points[0].x - 2.0f) < 1e-4f && std::abs(cloud.points[0].y) < 1e-4f, "Ray 0 must project to (2, 0, 0)");
    check(std::abs(cloud.points[1].x) < 1e-4f && std::abs(cloud.points[1].y - 3.0f) < 1e-4f, "Ray 1 must project to (0, 3, 0)");
  }

  // Duplicate nearby rays with voxel grid downsampling enabled
  sensor_msgs::msg::LaserScan dense_scan;
  dense_scan.angle_min       = 0.0f;
  dense_scan.angle_increment = 0.001f;
  dense_scan.range_min       = 0.1f;
  dense_scan.range_max       = 10.0f;
  dense_scan.ranges.assign(20, 2.0f);
  const auto ds_cloud = map_tools::ScanToPointCloud::project_scan_to_cloud(dense_scan, true, 0.2);
  check(!ds_cloud.empty() && ds_cloud.size() < 20, "Voxel grid filter must downsample dense rays");

  if (g_failures > 0) {
    std::cerr << "test_scan_to_pointcloud FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_scan_to_pointcloud PASSED\n";
  return 0;
}
