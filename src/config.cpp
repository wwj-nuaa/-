#include "infantry_aim/config.hpp"

#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace infantry_aim {
namespace {

template <typename T>
T require(const YAML::Node& node, const char* key) {
  if (!node[key]) throw std::runtime_error(std::string("Missing config key: ") + key);
  return node[key].as<T>();
}

ArmorColor parse_color(const std::string& color) {
  if (color == "red") return ArmorColor::kRed;
  if (color == "blue") return ArmorColor::kBlue;
  throw std::runtime_error("detector.enemy_color must be red or blue");
}

}  // namespace

AppConfig load_config(const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  AppConfig config;
  const YAML::Node serial = root["serial"];
  const YAML::Node camera = root["camera"];
  const YAML::Node detector = root["detector"];
  const YAML::Node yolo = root["yolo"];
  const YAML::Node predictor = root["predictor"];
  const YAML::Node selector = root["selector"];
  const YAML::Node controller = root["controller"];
  const YAML::Node intrinsics = controller["intrinsics"];

  config.serial.device = require<std::string>(serial, "device");
  config.serial.baud_rate = require<int>(serial, "baud_rate");
  config.camera.exposure_us = require<double>(camera, "exposure_us");
  config.camera.gain_db = require<double>(camera, "gain_db");

  config.detector.enemy_color = parse_color(require<std::string>(detector, "enemy_color"));
  config.detector.color_threshold = require<int>(detector, "color_threshold");
  config.detector.brightness_threshold = require<int>(detector, "brightness_threshold");
  config.detector.min_light_aspect_ratio = require<double>(detector, "min_light_aspect_ratio");
  config.detector.max_light_angle_deg = require<double>(detector, "max_light_angle_deg");
  config.detector.min_light_height_px = require<double>(detector, "min_light_height_px");
  config.detector.min_pair_ratio = require<double>(detector, "min_pair_ratio");
  config.detector.max_pair_ratio = require<double>(detector, "max_pair_ratio");
  config.detector.max_pair_angle_deg = require<double>(detector, "max_pair_angle_deg");

  // YOLO settings are intentionally optional: traditional builds must not need
  // a model file.  A YOLO build validates model_path in its own backend.
  if (yolo) {
    if (yolo["model_path"]) config.yolo.model_path = yolo["model_path"].as<std::string>();
    if (yolo["input_width"]) config.yolo.input_width = yolo["input_width"].as<int>();
    if (yolo["input_height"]) config.yolo.input_height = yolo["input_height"].as<int>();
    if (yolo["confidence_threshold"])
      config.yolo.confidence_threshold = yolo["confidence_threshold"].as<double>();
    if (yolo["nms_iou_threshold"])
      config.yolo.nms_iou_threshold = yolo["nms_iou_threshold"].as<double>();
    if (yolo["red_class_ids"])
      config.yolo.red_class_ids = yolo["red_class_ids"].as<std::vector<int>>();
    if (yolo["blue_class_ids"])
      config.yolo.blue_class_ids = yolo["blue_class_ids"].as<std::vector<int>>();
  }

  config.predictor.prediction_delay_s = require<double>(predictor, "prediction_delay_s");
  config.predictor.max_lost_s = require<double>(predictor, "max_lost_s");
  config.predictor.alpha = require<double>(predictor, "alpha");
  config.predictor.beta = require<double>(predictor, "beta");
  config.predictor.max_match_distance_px = require<double>(predictor, "max_match_distance_px");

  // The selector section is optional so existing configuration files keep
  // working; omitted values use the defaults in TargetSelectorConfig.
  if (selector) {
    if (selector["center_weight"])
      config.selector.center_weight = selector["center_weight"].as<double>();
    if (selector["confidence_weight"])
      config.selector.confidence_weight = selector["confidence_weight"].as<double>();
    if (selector["acquire_score_threshold"])
      config.selector.acquire_score_threshold = selector["acquire_score_threshold"].as<double>();
    if (selector["acquire_confirm_frames"])
      config.selector.acquire_confirm_frames = selector["acquire_confirm_frames"].as<int>();
    if (selector["candidate_stability_distance_px"])
      config.selector.candidate_stability_distance_px =
          selector["candidate_stability_distance_px"].as<double>();
    if (selector["association_gate_base_px"])
      config.selector.association_gate_base_px = selector["association_gate_base_px"].as<double>();
    if (selector["association_gate_speed_factor"])
      config.selector.association_gate_speed_factor =
          selector["association_gate_speed_factor"].as<double>();
    if (selector["association_gate_size_factor"])
      config.selector.association_gate_size_factor =
          selector["association_gate_size_factor"].as<double>();
  }

  config.controller.intrinsics.fx = require<double>(intrinsics, "fx");
  config.controller.intrinsics.fy = require<double>(intrinsics, "fy");
  config.controller.intrinsics.cx = require<double>(intrinsics, "cx");
  config.controller.intrinsics.cy = require<double>(intrinsics, "cy");
  config.controller.max_yaw_rate_rad_s = require<double>(controller, "max_yaw_rate_rad_s");
  config.controller.max_pitch_rate_rad_s = require<double>(controller, "max_pitch_rate_rad_s");
  config.controller.lost_target_hold_s = require<double>(controller, "lost_target_hold_s");

  if (config.serial.baud_rate <= 0 || config.camera.exposure_us <= 0.0 ||
      config.controller.intrinsics.fx <= 0.0 || config.controller.intrinsics.fy <= 0.0 ||
      config.controller.max_yaw_rate_rad_s <= 0.0 || config.controller.max_pitch_rate_rad_s <= 0.0 ||
      config.predictor.prediction_delay_s < 0.0 || config.predictor.max_lost_s < 0.0 ||
      config.predictor.alpha <= 0.0 || config.predictor.alpha > 1.0 ||
      config.predictor.beta < 0.0 || !std::isfinite(config.predictor.max_match_distance_px) ||
      config.predictor.max_match_distance_px <= 0.0 ||
      config.yolo.input_width <= 0 || config.yolo.input_height <= 0 ||
      config.yolo.confidence_threshold <= 0.0 || config.yolo.confidence_threshold > 1.0 ||
      config.yolo.nms_iou_threshold <= 0.0 || config.yolo.nms_iou_threshold > 1.0) {
    throw std::runtime_error("Configuration contains a non-positive hardware or controller value");
  }
  if (!std::isfinite(config.selector.center_weight) || config.selector.center_weight < 0.0 ||
      !std::isfinite(config.selector.confidence_weight) || config.selector.confidence_weight < 0.0 ||
      config.selector.center_weight + config.selector.confidence_weight <= 0.0 ||
      !std::isfinite(config.selector.acquire_score_threshold) ||
      config.selector.acquire_score_threshold < 0.0 ||
      config.selector.acquire_score_threshold > 1.0 ||
      config.selector.acquire_confirm_frames < 1 ||
      !std::isfinite(config.selector.candidate_stability_distance_px) ||
      config.selector.candidate_stability_distance_px <= 0.0 ||
      !std::isfinite(config.selector.association_gate_base_px) ||
      config.selector.association_gate_base_px <= 0.0 ||
      !std::isfinite(config.selector.association_gate_speed_factor) ||
      config.selector.association_gate_speed_factor < 0.0 ||
      !std::isfinite(config.selector.association_gate_size_factor) ||
      config.selector.association_gate_size_factor < 0.0) {
    throw std::runtime_error("Configuration contains invalid target selector values");
  }
  return config;
}

}  // namespace infantry_aim

