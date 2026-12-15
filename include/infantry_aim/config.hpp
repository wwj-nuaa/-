#pragma once

#include <cstdint>
#include <string>
#include <vector>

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

// Used only when a YOLO detector is selected at CMake configure time.  The
// detector remains an independent module, so changing these values does not
// affect camera, UART, prediction, or gimbal-control code.
struct YoloDetectorConfig {
  std::string model_path;
  int input_width = 640;
  int input_height = 640;
  double confidence_threshold = 0.50;
  double nms_iou_threshold = 0.45;
  // Class IDs for the two team colours.  An empty selected list accepts every
  // class, which is useful for a model trained only on one enemy colour.
  std::vector<int> red_class_ids;
  std::vector<int> blue_class_ids;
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

struct TargetSelectorConfig {
  double center_weight = 0.7;
  double confidence_weight = 0.3;
  double acquire_score_threshold = 0.20;
  int acquire_confirm_frames = 2;
  double candidate_stability_distance_px = 80.0;
  double association_gate_base_px = 48.0;
  double association_gate_speed_factor = 1.5;
  double association_gate_size_factor = 0.5;
};

struct AppConfig {
  SerialConfig serial;
  CameraConfig camera;
  DetectorConfig detector;
  YoloDetectorConfig yolo;
  PredictorConfig predictor;
  TargetSelectorConfig selector;
  ControllerConfig controller;
};

AppConfig load_config(const std::string& path);

}  // namespace infantry_aim

