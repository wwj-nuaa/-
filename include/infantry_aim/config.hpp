#pragma once

#include <cstdint>
#include <string>

#include "infantry_aim/types.hpp"

namespace infantry_aim {

enum class ArmorColor { kRed, kBlue };

struct DetectorConfig {
  ArmorColor enemy_color = ArmorColor::kRed;
  int color_threshold = 45;
  int brightness_threshold = 130;
  double min_light_aspect_ratio = 1.8;
  double max_light_angle_deg = 35.0;
  double min_light_height_px = 8.0;
  double min_pair_ratio = 0.8;
  double max_pair_ratio = 5.0;
  double max_pair_angle_deg = 15.0;
};

struct SerialConfig {
  std::string device = "/dev/ttyUSB0";
  int baud_rate = 115200;
};

struct CameraConfig {
  double exposure_us = 3000.0;
  double gain_db = 8.0;
};

struct ControllerConfig {
  CameraIntrinsics intrinsics;
  double max_yaw_rate_rad_s = 8.0;
  double max_pitch_rate_rad_s = 8.0;
  double lost_target_hold_s = 0.08;
};

struct PredictorConfig {
  double prediction_delay_s = 0.03;
  double max_lost_s = 0.10;
  double alpha = 1.0;
  double beta = 1.0;
  double max_match_distance_px = 160.0;
};

struct AppConfig {
  SerialConfig serial;
  CameraConfig camera;
  DetectorConfig detector;
  PredictorConfig predictor;
  ControllerConfig controller;
};

AppConfig load_config(const std::string& path);

}  // namespace infantry_aim

