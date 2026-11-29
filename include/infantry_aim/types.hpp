#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

namespace infantry_aim {

enum class Mode : std::uint8_t {
  kIdle = 1,
  kAutoAim = 2,
};

struct Quaternion {
  float w = 1.0F;
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

struct VisionState {
  Mode mode = Mode::kIdle;
  float bullet_speed_mps = 0.0F;
  Quaternion gimbal_quaternion;
  std::uint32_t controller_time_us = 0;
  // True only when the controller confirms both attitude and bullet speed are valid.
  bool data_valid = false;
};

struct AimCommand {
  float yaw_relative_rad = 0.0F;
  float pitch_relative_rad = 0.0F;
  float yaw_velocity_rad_s = 0.0F;
  float pitch_velocity_rad_s = 0.0F;
  bool target_valid = false;
};

struct ArmorDetection {
  cv::Point2f center;
  std::array<cv::Point2f, 4> corners{};
  float confidence = 0.0F;
};

struct CameraIntrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

}  // namespace infantry_aim

