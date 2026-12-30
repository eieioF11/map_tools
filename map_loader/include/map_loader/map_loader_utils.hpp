#pragma once

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// opencv
#include <opencv2/imgcodecs.hpp>
// common_utils
#include "common_utils/common_utils.hpp"
// yaml-cpp
#include <yaml-cpp/yaml.h>

namespace map_tools {

  enum class MapMode {
    /**
     * Together with associated threshold values (occupied and free):
     *   occ > occupied_thresh - Occupied (100)
     *   free_thresh <= occ <= occupied_thresh - Unknown (-1)
     *   occ < free_thresh - Free (0)
     */
    Trinary,
    /**
     * Together with associated threshold values (occupied and free):
     *   occ > occupied_thresh - Occupied (100)
     *   occ < free_thresh - Free (0)
     *   otherwise linearly interpolated into [0, 100]
     */
    Scale,
    /**
     * Pixel intensity directly mapped:
     *   [0, 100] -> Free..Occupied, >= 101 -> Unknown (-1)
     */
    Raw,
  };

  struct LoadParameters {
    std::string image_file_name;
    double resolution{0.0};
    std::vector<double> origin{0.0, 0.0, 0.0};
    double free_thresh{0.196};
    double occupied_thresh{0.65};
    MapMode mode{MapMode::Trinary};
    bool negate{false};
  };

  /**
   * @brief Convert a MapMode enum value to its lowercase YAML string representation
   * @param map_mode MapMode value to convert
   * @return String representation ("trinary", "scale", or "raw")
   */
  inline std::string map_mode_to_string(MapMode map_mode) {
    static const std::unordered_map<MapMode, std::string> kMapModeMap = {
        {MapMode::Trinary, "trinary"},
        {MapMode::Scale, "scale"},
        {MapMode::Raw, "raw"},
    };
    const auto it = kMapModeMap.find(map_mode);
    if (it == kMapModeMap.end()) {
      throw std::invalid_argument("Invalid MapMode value");
    }
    return it->second;
  }

  /**
   * @brief Parse a MapMode enum value from its YAML string representation
   * @param map_mode Mode name string ("trinary", "scale", or "raw")
   * @return Parsed MapMode enum value
   */
  inline MapMode map_mode_from_string(const std::string& map_mode) {
    static const std::unordered_map<std::string, MapMode> kMapModeMap = {
        {"trinary", MapMode::Trinary},
        {"scale", MapMode::Scale},
        {"raw", MapMode::Raw},
    };
    const auto it = kMapModeMap.find(map_mode);
    if (it == kMapModeMap.end()) {
      throw std::invalid_argument("Unsupported map mode: " + map_mode);
    }
    return it->second;
  }

  /**
   * @brief Utility class for loading ROS 2 map YAML + image files into ext::GridMap.
   */
  class MapLoaderUtils {
  private:
    std::shared_ptr<spdlog::logger> logger_;

    static constexpr int8_t OCC_GRID_UNKNOWN  = -1;
    static constexpr int8_t OCC_GRID_FREE     = 0;
    static constexpr int8_t OCC_GRID_OCCUPIED = 100;

    /**
     * @brief Extract a required typed value from a YAML node with contextual error reporting
     * @param node Parent YAML node
     * @param key Key name to read
     * @return Parsed value of type T
     */
    template <typename T>
    T yaml_get_value(const YAML::Node& node, const std::string& key) const {
      if (!node[key] || !node[key].IsDefined()) {
        throw std::runtime_error("Missing required YAML key '" + key + "'");
      }
      try {
        return node[key].as<T>();
      } catch (const YAML::Exception& e) {
        std::stringstream ss;
        ss << "Failed to parse YAML tag '" << key << "' for reason: " << e.msg;
        throw YAML::Exception(e.mark, ss.str());
      }
    }

    /**
     * @brief Parse a ROS map YAML metadata file into LoadParameters
     * @param yaml_filename Path to the YAML map metadata file
     * @return Parsed LoadParameters structure
     */
    LoadParameters loadMapYaml(const std::string& yaml_filename) const {
      YAML::Node doc = YAML::LoadFile(yaml_filename);

      LoadParameters load_parameters;

      std::string image_file_name = yaml_get_value<std::string>(doc, "image");
      if (image_file_name.empty()) {
        throw YAML::Exception(doc["image"].Mark(), "The image tag was empty.");
      }
      std::filesystem::path img_path(image_file_name);
      if (img_path.is_relative()) {
        img_path = std::filesystem::path(yaml_filename).parent_path() / img_path;
      }
      load_parameters.image_file_name = img_path.string();

      load_parameters.resolution = yaml_get_value<double>(doc, "resolution");
      if (load_parameters.resolution <= 0.0) {
        throw std::runtime_error("Map resolution must be positive");
      }

      load_parameters.origin = yaml_get_value<std::vector<double>>(doc, "origin");
      if (load_parameters.origin.size() != 3) {
        throw YAML::Exception(doc["origin"].Mark(),
                              "value of the 'origin' tag should have 3 elements, not " + std::to_string(load_parameters.origin.size()));
      }
      load_parameters.free_thresh     = yaml_get_value<double>(doc, "free_thresh");
      load_parameters.occupied_thresh = yaml_get_value<double>(doc, "occupied_thresh");

      auto map_mode_node = doc["mode"];
      if (!map_mode_node.IsDefined()) {
        load_parameters.mode = MapMode::Trinary;
      } else {
        load_parameters.mode = map_mode_from_string(map_mode_node.as<std::string>());
      }

      try {
        load_parameters.negate = (yaml_get_value<int>(doc, "negate") != 0);
      } catch (const YAML::Exception&) {
        load_parameters.negate = yaml_get_value<bool>(doc, "negate");
      }

      logger_->debug("[map_io]: image: {}", load_parameters.image_file_name);
      logger_->debug("[map_io]: resolution: {}", load_parameters.resolution);
      logger_->debug("[map_io]: origin: [{}, {}, {}]", load_parameters.origin[0], load_parameters.origin[1], load_parameters.origin[2]);
      logger_->debug("[map_io]: free_thresh: {}, occupied_thresh: {}", load_parameters.free_thresh, load_parameters.occupied_thresh);
      logger_->debug("[map_io]: mode: {}, negate: {}", map_mode_to_string(load_parameters.mode), load_parameters.negate);
      return load_parameters;
    }

    /**
     * @brief Decode the grayscale map image into an ext::GridMap using ROS map_server conventions
     * @param load_parameters Parsed YAML parameters specifying image path, thresholds, and mode
     * @return Populated ext::GridMap instance
     */
    ext::GridMap load_map_from_file(const LoadParameters& load_parameters) const {
      logger_->debug("Load map image: {}", load_parameters.image_file_name);
      cv::Mat raw_img = cv::imread(load_parameters.image_file_name, cv::IMREAD_GRAYSCALE);
      if (raw_img.empty()) {
        throw std::runtime_error("Failed to open or decode map image: " + load_parameters.image_file_name);
      }

      ext::map_info_t map_info;
      map_info.width      = static_cast<uint32_t>(raw_img.cols);
      map_info.height     = static_cast<uint32_t>(raw_img.rows);
      map_info.resolution = load_parameters.resolution;
      map_info.origin.x() = load_parameters.origin[0];
      map_info.origin.y() = load_parameters.origin[1];
      map_info.origin.z() = load_parameters.origin[2]; // yaw [rad]

      ext::GridMap map;
      map.info = map_info;
      map.data.resize(static_cast<size_t>(map_info.width) * static_cast<size_t>(map_info.height));

      const double thresh_span = load_parameters.occupied_thresh - load_parameters.free_thresh;

      for (uint32_t y = 0; y < map.info.height; ++y) {
        const uint8_t* row_ptr = raw_img.ptr<uint8_t>(static_cast<int>(y));
        const size_t dst_row   = static_cast<size_t>(map.info.height - y - 1) * static_cast<size_t>(map.info.width);
        for (uint32_t x = 0; x < map.info.width; ++x) {
          const uint8_t raw_val = row_ptr[x];
          const double pixel    = static_cast<double>(raw_val) / 255.0;
          const double occ      = load_parameters.negate ? pixel : (1.0 - pixel);

          int8_t map_cell = OCC_GRID_UNKNOWN;
          switch (load_parameters.mode) {
            case MapMode::Trinary:
              if (occ > load_parameters.occupied_thresh) {
                map_cell = OCC_GRID_OCCUPIED;
              } else if (occ < load_parameters.free_thresh) {
                map_cell = OCC_GRID_FREE;
              } else {
                map_cell = OCC_GRID_UNKNOWN;
              }
              break;
            case MapMode::Scale:
              if (occ > load_parameters.occupied_thresh) {
                map_cell = OCC_GRID_OCCUPIED;
              } else if (occ < load_parameters.free_thresh) {
                map_cell = OCC_GRID_FREE;
              } else if (thresh_span > 1e-9) {
                const double ratio = (occ - load_parameters.free_thresh) / thresh_span;
                const int val      = static_cast<int>(std::lround(ratio * 100.0));
                map_cell           = static_cast<int8_t>(std::clamp(val, static_cast<int>(OCC_GRID_FREE), static_cast<int>(OCC_GRID_OCCUPIED)));
              } else {
                map_cell = OCC_GRID_UNKNOWN;
              }
              break;
            case MapMode::Raw:
              if (raw_val <= static_cast<uint8_t>(OCC_GRID_OCCUPIED)) {
                map_cell = static_cast<int8_t>(raw_val);
              } else {
                map_cell = OCC_GRID_UNKNOWN;
              }
              break;
          }
          map.data[dst_row + x] = map_cell;
        }
      }
      return map;
    }

  public:
    /**
     * @brief Construct MapLoaderUtils and initialize its spdlog logger
     */
    MapLoaderUtils() {
      logger_ = spdlog::get("MapLoaderUtils");
      if (!logger_) {
        logger_ = spdlog::stdout_color_mt("MapLoaderUtils");
      }
      logger_->set_level(spdlog::level::debug);
    }

    /**
     * @brief Set the verbosity level of the internal logger
     * @param log_level Desired spdlog log level
     */
    void set_log_level(spdlog::level::level_enum log_level) {
      if (logger_) logger_->set_level(log_level);
    }

    /**
     * @brief Load a map from a YAML metadata file and its referenced image file
     * @param yaml_file Path to the map YAML file
     * @return Loaded ext::GridMap on success, or std::nullopt on error
     */
    std::optional<ext::GridMap> load_map(const std::string& yaml_file) const {
      logger_->debug("Load map from file: {}", yaml_file);
      LoadParameters load_parameters;
      try {
        load_parameters = loadMapYaml(yaml_file);
      } catch (const YAML::Exception& e) {
        logger_->error("Failed to parse map YAML '{}': {}", yaml_file, e.what());
        return std::nullopt;
      } catch (const std::exception& e) {
        logger_->error("Failed to load map YAML '{}': {}", yaml_file, e.what());
        return std::nullopt;
      }

      try {
        return load_map_from_file(load_parameters);
      } catch (const std::exception& e) {
        logger_->error("Failed to load map image '{}': {}", load_parameters.image_file_name, e.what());
        return std::nullopt;
      }
    }
  };

} // namespace map_tools
