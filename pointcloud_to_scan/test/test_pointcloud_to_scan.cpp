#include <cmath>
#include <iostream>
#include <limits>

#include "pointcloud_to_scan/pointcloud_to_scan_component.hpp"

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
  map_tools::ScanConversionConfig cfg;
  cfg.angle_min       = -M_PI / 2.0;
  cfg.angle_max       = M_PI / 2.0;
  cfg.angle_increment = M_PI / 4.0; // 5 bins: -90, -45, 0, +45, +90 deg
  cfg.range_min       = 0.2;
  cfg.range_max       = 10.0;

  std_msgs::msg::Header hdr;
  hdr.frame_id = "base_laser";

  // 1. Multiple points in same bin keep closest, boundary angle_max included, out-of-range skipped
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.points.emplace_back(5.0f, 0.0f, 0.0f);  // angle=0, r=5
    cloud.points.emplace_back(2.0f, 0.0f, 0.0f);  // angle=0, r=2 (closer -> must win)
    cloud.points.emplace_back(0.0f, 3.0f, 0.0f);  // angle=+pi/2 == angle_max, r=3 (last bin!)
    cloud.points.emplace_back(0.05f, 0.0f, 0.0f); // below range_min -> ignored
    cloud.points.emplace_back(20.0f, 0.0f, 0.0f); // above range_max -> ignored

    const auto scan = map_tools::PointCloudToScan::convert_cloud_to_scan(cloud, hdr, cfg);
    check(scan.ranges.size() == 5, "Scan must have 5 angular bins including angle_max");
    check(std::abs(scan.ranges[2] - 2.0f) < 1e-4f, "Bin at 0 rad must keep closest range (2.0 m)");
    check(std::abs(scan.ranges[4] - 3.0f) < 1e-4f, "Boundary bin at angle_max (+pi/2) must record 3.0 m");
    check(std::isinf(scan.ranges[0]), "Unoccupied bin must be +inf");
  }

  // 2. Empty cloud produces valid all-inf scan (so downstream maps clear obstacles)
  {
    pcl::PointCloud<pcl::PointXYZ> empty;
    const auto scan = map_tools::PointCloudToScan::convert_cloud_to_scan(empty, hdr, cfg);
    check(scan.ranges.size() == 5, "Empty cloud must still output full-size scan");
    bool all_inf = true;
    for (float r : scan.ranges) {
      if (!std::isinf(r)) all_inf = false;
    }
    check(all_inf, "Empty cloud scan must be all +inf");
  }

  if (g_failures > 0) {
    std::cerr << "test_pointcloud_to_scan FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_pointcloud_to_scan PASSED\n";
  return 0;
}
