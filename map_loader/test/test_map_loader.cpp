#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "map_loader/map_loader_utils.hpp"

namespace {

  int g_failures = 0;

  void check(bool cond, const char* msg) {
    if (!cond) {
      std::cerr << "[FAIL] " << msg << "\n";
      ++g_failures;
    }
  }

  void write_yaml(const std::filesystem::path& yaml_path, const std::string& img_name, const std::string& mode, int negate) {
    std::ofstream ofs(yaml_path);
    ofs << "image: " << img_name << "\n"
        << "mode: " << mode << "\n"
        << "resolution: 0.1\n"
        << "origin: [-1.0, -2.0, 0.5]\n"
        << "negate: " << negate << "\n"
        << "occupied_thresh: 0.65\n"
        << "free_thresh: 0.196\n";
  }

} // namespace

int main() {
  const auto tmp_dir = std::filesystem::temp_directory_path() / "map_tools_test_map_loader";
  std::filesystem::create_directories(tmp_dir);

  // 2x2 image:
  // row 0 (top -> grid y=1): [0 (black), 205 (unknown gray)]
  // row 1 (bot -> grid y=0): [254 (white), 128 (mid gray)]
  cv::Mat img(2, 2, CV_8UC1);
  img.at<uint8_t>(0, 0) = 0;
  img.at<uint8_t>(0, 1) = 205;
  img.at<uint8_t>(1, 0) = 254;
  img.at<uint8_t>(1, 1) = 128;
  const auto pgm_path = tmp_dir / "test.pgm";
  cv::imwrite(pgm_path.string(), img);

  map_tools::MapLoaderUtils loader;
  loader.set_log_level(spdlog::level::warn);

  // 1. Trinary mode (negate=0): black=occupied(100), gray205=unknown(-1), white254=free(0), gray128=unknown(-1)
  {
    const auto yaml_path = tmp_dir / "trinary.yaml";
    write_yaml(yaml_path, "test.pgm", "trinary", 0);
    const auto map = loader.load_map(yaml_path.string());
    check(map.has_value(), "Trinary map must load successfully");
    if (map) {
      check(map->info.width == 2 && map->info.height == 2, "Map dimensions must be 2x2");
      check(std::abs(map->info.origin.z() - 0.5) < 1e-6, "Origin yaw must be preserved");
      // Image row 1 -> grid y=0, image row 0 -> grid y=1
      check(map->at(0, 0) == 0, "White pixel (254) must be FREE (0)");
      check(map->at(1, 0) == -1, "Mid-gray pixel (128) must be UNKNOWN (-1)");
      check(map->at(0, 1) == 100, "Black pixel (0) must be OCCUPIED (100)");
      check(map->at(1, 1) == -1, "Unknown gray pixel (205, occ=0.1961) must be UNKNOWN (-1)");
    }
  }

  // 2. Trinary mode (negate=1): black=free(0), white=occupied(100), mid-gray=unknown(-1)
  {
    const auto yaml_path = tmp_dir / "trinary_neg.yaml";
    write_yaml(yaml_path, "test.pgm", "trinary", 1);
    const auto map = loader.load_map(yaml_path.string());
    check(map.has_value(), "Negated trinary map must load");
    if (map) {
      check(map->at(0, 0) == 100, "Negated white pixel must be OCCUPIED (100)");
      check(map->at(0, 1) == 0, "Negated black pixel must be FREE (0)");
      check(map->at(1, 0) == -1, "Negated mid-gray pixel (0.502) must be UNKNOWN (-1)");
    }
  }

  // 3. Scale mode: mid-gray (128 -> occ=0.498) interpolates strictly between 0 and 100
  {
    const auto yaml_path = tmp_dir / "scale.yaml";
    write_yaml(yaml_path, "test.pgm", "scale", 0);
    const auto map = loader.load_map(yaml_path.string());
    check(map.has_value(), "Scale map must load");
    if (map) {
      check(map->at(0, 0) == 0, "Scale white pixel must be 0");
      check(map->at(0, 1) == 100, "Scale black pixel must be 100");
      check(map->at(1, 0) > 50 && map->at(1, 0) < 80, "Scale mid-gray pixel must interpolate near 67");
    }
  }

  // 4. Raw mode: pixel <= 100 preserved, > 100 -> -1
  {
    cv::Mat raw_img(1, 3, CV_8UC1);
    raw_img.at<uint8_t>(0, 0) = 0;
    raw_img.at<uint8_t>(0, 1) = 42;
    raw_img.at<uint8_t>(0, 2) = 205;
    cv::imwrite((tmp_dir / "raw.pgm").string(), raw_img);
    const auto yaml_path = tmp_dir / "raw.yaml";
    write_yaml(yaml_path, "raw.pgm", "raw", 0);
    const auto map = loader.load_map(yaml_path.string());
    check(map.has_value(), "Raw map must load");
    if (map) {
      check(map->at(0, 0) == 0 && map->at(1, 0) == 42 && map->at(2, 0) == -1, "Raw mode must preserve [0..100] and map >100 to -1");
    }
  }

  // 5. Missing image must return nullopt cleanly
  {
    const auto yaml_path = tmp_dir / "missing_img.yaml";
    write_yaml(yaml_path, "does_not_exist.pgm", "trinary", 0);
    const auto map = loader.load_map(yaml_path.string());
    check(!map.has_value(), "Missing image file must return nullopt");
  }

  std::filesystem::remove_all(tmp_dir);

  if (g_failures > 0) {
    std::cerr << "test_map_loader FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_map_loader PASSED\n";
  return 0;
}
