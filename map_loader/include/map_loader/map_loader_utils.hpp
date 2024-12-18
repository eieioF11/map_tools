#pragma once
#include <execution>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// opencv
#include <opencv2/opencv.hpp>
// common_utils
#include "common_utils/common_utils.hpp"
// yaml-cpp
#include "yaml-cpp/yaml.h"
#ifndef _WIN32
#include <libgen.h>
#else
#error no files <libgen.h>
#endif

namespace map_tools {
  enum class MapMode {
    /**
     * Together with associated threshold values (occupied and free):
     *   lightness >= occupied threshold - Occupied (100)
     *             ... (anything in between) - Unknown (-1)
     *    lightness <= free threshold - Free (0)
     */
    Trinary,
    /**
     * Together with associated threshold values (occupied and free):
     *   alpha < 1.0 - Unknown (-1)
     *   lightness >= occ_th - Occupied (100)
     *             ... (linearly interpolate to)
     *   lightness <= free_th - Free (0)
     */
    Scale,
    /**
     * Lightness = 0 - Free (0)
     *          ... (linearly interpolate to)
     * Lightness = 100 - Occupied (100)
     * Lightness >= 101 - Unknown
     */
    Raw,
  };

  struct LoadParameters {
    std::string image_file_name;
    double resolution{0};
    std::vector<double> origin{0, 0, 0};
    double free_thresh;
    double occupied_thresh;
    MapMode mode;
    bool negate;
  };

  std::string map_mode_to_string(MapMode map_mode) {
    std::unordered_map<MapMode, std::string> map_mode_map = {
        {MapMode::Trinary, "trinary"},
        {MapMode::Scale, "scale"},
        {MapMode::Raw, "raw"},
    };
    if (map_mode_map.find(map_mode) == map_mode_map.end()) throw std::invalid_argument("map_mode");
    return map_mode_map[map_mode];
  }

  MapMode map_mode_from_string(std::string map_mode) {
    std::unordered_map<std::string, MapMode> map_mode_map = {
        {"trinary", MapMode::Trinary},
        {"scale", MapMode::Scale},
        {"raw", MapMode::Raw},
    };
    if (map_mode_map.find(map_mode) == map_mode_map.end()) throw std::invalid_argument("map_mode");
    return map_mode_map[map_mode];
  }

  class MapLoaderUtils {
  private:
    // log
    ext::Logger logger;

    static constexpr int8_t OCC_GRID_UNKNOWN  = -1;
    static constexpr int8_t OCC_GRID_FREE     = 0;
    static constexpr int8_t OCC_GRID_OCCUPIED = 100;

    template <typename T>
    T yaml_get_value(const YAML::Node& node, const std::string& key) {
      try {
        return node[key].as<T>();
      } catch (YAML::Exception& e) {
        std::stringstream ss;
        ss << "Failed to parse YAML tag '" << key << "' for reason: " << e.msg;
        throw YAML::Exception(e.mark, ss.str());
      }
    }

    LoadParameters loadMapYaml(const std::string& yaml_filename) {
      YAML::Node doc = YAML::LoadFile(yaml_filename);

      LoadParameters load_parameters;

      auto image_file_name = yaml_get_value<std::string>(doc, "image");
      if (image_file_name.empty()) {
        throw YAML::Exception(doc["image"].Mark(), "The image tag was empty.");
      }
      if (image_file_name[0] != '/') {
        // dirname takes a mutable char *, so we copy into a vector
        std::vector<char> fname_copy(yaml_filename.begin(), yaml_filename.end());
        fname_copy.push_back('\0');
        image_file_name = std::string(dirname(fname_copy.data())) + '/' + image_file_name;
      }
      load_parameters.image_file_name = image_file_name;

      load_parameters.resolution = yaml_get_value<double>(doc, "resolution");
      load_parameters.origin     = yaml_get_value<std::vector<double>>(doc, "origin");
      if (load_parameters.origin.size() != 3) {
        throw YAML::Exception(doc["origin"].Mark(),
                              "value of the 'origin' tag should have 3 elements, not " + std::to_string(load_parameters.origin.size()));
      }
      load_parameters.free_thresh     = yaml_get_value<double>(doc, "free_thresh");
      load_parameters.occupied_thresh = yaml_get_value<double>(doc, "occupied_thresh");

      auto map_mode_node = doc["mode"];
      if (!map_mode_node.IsDefined())
        load_parameters.mode = MapMode::Trinary;
      else
        load_parameters.mode = map_mode_from_string(map_mode_node.as<std::string>());

      try {
        load_parameters.negate = yaml_get_value<int>(doc, "negate");
      } catch (YAML::Exception&) {
        load_parameters.negate = yaml_get_value<bool>(doc, "negate");
      }

      std::cout << logger.DEBUG() << "[map_io]: resolution: " << load_parameters.resolution << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: origin[0]: " << load_parameters.origin[0] << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: origin[1]: " << load_parameters.origin[1] << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: origin[2]: " << load_parameters.origin[2] << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: free_thresh: " << load_parameters.free_thresh << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: occupied_thresh: " << load_parameters.occupied_thresh << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: mode: " << map_mode_to_string(load_parameters.mode) << logger.endl;
      std::cout << logger.DEBUG() << "[map_io]: negate: " << load_parameters.negate << logger.endl;
      return load_parameters;
    }

    ext::GridMap load_map_from_file(const LoadParameters& load_parameters) {
      std::cout << logger.DEBUG() << "Load map from file: " << load_parameters.image_file_name << logger.endl;
      cv::Mat img = cv::imread(load_parameters.image_file_name, CV_8UC1);
      img.convertTo(img, CV_32FC1, 1.0);
      ext::map_info_t map_info;
      map_info.width      = img.cols;
      map_info.height     = img.rows;
      map_info.resolution = load_parameters.resolution;
      map_info.origin.x() = load_parameters.origin[0];
      map_info.origin.y() = load_parameters.origin[1];
      map_info.origin.z() = load_parameters.origin[2];
      ext::GridMap map;
      map.info = map_info;
      map.data.resize(map_info.width * map_info.height);
      for (size_t y = 0; y < map.info.height; y++) {
        for (size_t x = 0; x < map.info.width; x++) {
          float pixel = img.at<float>(y, x);
          float occ   = (load_parameters.negate ? pixel : 1.0 - pixel);
          int8_t map_cell;
          switch (load_parameters.mode) {
            case MapMode::Trinary:
              if (load_parameters.occupied_thresh < occ)
                map_cell = OCC_GRID_OCCUPIED;
              else if (occ < load_parameters.free_thresh)
                map_cell = OCC_GRID_FREE;
              else
                map_cell = OCC_GRID_UNKNOWN;
              break;
            case MapMode::Scale:
              map_cell = OCC_GRID_UNKNOWN;
              if (load_parameters.occupied_thresh < occ)
                map_cell = OCC_GRID_OCCUPIED;
              else if (occ < load_parameters.free_thresh)
                map_cell = OCC_GRID_FREE;
              else
                map_cell = std::rint((occ - load_parameters.free_thresh) / (load_parameters.occupied_thresh - load_parameters.free_thresh) * 100.0);
              break;
            case MapMode::Raw:
              double occ_percent = std::round(pixel * 255);
              if (OCC_GRID_FREE <= occ_percent && occ_percent <= OCC_GRID_OCCUPIED)
                map_cell = static_cast<int8_t>(occ_percent);
              else
                map_cell = OCC_GRID_UNKNOWN;
              break;
          }
          map.data[map.info.width * (map.info.height - y - 1) + x] = map_cell;
        }
      }
      return map;
    }

  public:
    MapLoaderUtils() {logger.set_log_level(ext::LogLevel::DEBUG);}
    void set_log_level(ext::LogLevel log_level) { logger.set_log_level(log_level); }
    std::optional<ext::GridMap> load_map(std::string yaml_file) {
      std::cout << logger.DEBUG() << "Load map from file: " << yaml_file << logger.endl;
      LoadParameters load_parameters;
      try {
        load_parameters = loadMapYaml(yaml_file);
      } catch (YAML::Exception& e) {
        std::cerr << logger.ERROR() << "Failed to parse map file: " << e.what() << logger.endl;
        return std::nullopt;
      } catch (const std::exception& e) {
        std::cerr << logger.ERROR() << "Failed to load map file: " << e.what() << logger.endl;
        return std::nullopt;
      }

      try {
        return load_map_from_file(load_parameters);
      } catch (const std::exception& e) {
        std::cerr << logger.ERROR() << "Failed to load map file: " << e.what() << logger.endl;
        return std::nullopt;
      }
      return std::nullopt;
    }
  };
} // namespace map_tools
