#pragma once

#include <algorithm>
#include <chrono>
#include <cctype>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/config.hpp"
#include "infantry_aim/types.hpp"

namespace visual_test {

inline infantry_aim::AppConfig read_config(int argc, char** argv, int required_arguments) {
  if (argc != required_arguments || std::string(argv[1]) != "--config") {
    throw std::runtime_error("Use --config configs/infantry.yaml followed by the documented input path");
  }
  return infantry_aim::load_config(argv[2]);
}

inline std::string optional_csv_path(int argc, char** argv, int first_argument,
                                     const std::string& usage) {
  std::string path;
  for (int index = first_argument; index < argc; ++index) {
    if (std::string(argv[index]) != "--csv" || !path.empty() || index + 1 >= argc) {
      throw std::runtime_error(usage);
    }
    path = argv[++index];
    if (path.empty()) throw std::runtime_error(usage);
  }
  return path;
}

inline infantry_aim::VisionState valid_auto_aim_state() {
  infantry_aim::VisionState state;
  state.mode = infantry_aim::Mode::kAutoAim;
  state.data_valid = true;
  state.gimbal_quaternion.w = 1.0F;
  return state;
}

inline double steady_seconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

inline std::optional<infantry_aim::ArmorDetection> best_detection(
    infantry_aim::ArmorDetector& detector, const cv::Mat& image) {
  const std::vector<infantry_aim::ArmorDetection> detections = detector.detect(image);
  if (detections.empty()) return std::nullopt;
  return detections.front();
}

inline bool exit_requested(int key) {
  return key == 27 || key == 'q' || key == 'Q';
}

inline std::vector<std::filesystem::path> image_paths(const std::filesystem::path& input) {
  const auto is_image = [](const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return extension == ".png" || extension == ".jpg" || extension == ".jpeg" ||
           extension == ".bmp" || extension == ".ppm";
  };
  std::vector<std::filesystem::path> paths;
  if (std::filesystem::is_regular_file(input) && is_image(input)) {
    paths.push_back(input);
  } else if (std::filesystem::is_directory(input)) {
    for (const auto& entry : std::filesystem::directory_iterator(input)) {
      if (entry.is_regular_file() && is_image(entry.path())) paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
  }
  if (paths.empty()) throw std::runtime_error("No readable image files were found");
  return paths;
}

}  // namespace visual_test
