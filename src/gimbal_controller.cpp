#include "infantry_aim/gimbal_controller.hpp"

#include <algorithm>
#include <cmath>

namespace infantry_aim {
namespace {

double clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(value, upper));
}

}  // namespace

GimbalController::GimbalController(ControllerConfig config) : config_(config) {}

void GimbalController::reset() {
  previous_command_.reset();
  previous_time_s_ = 0.0;
  last_target_time_s_ = -1.0;
}

AimCommand GimbalController::update(const VisionState& state,
                                    const std::optional<ArmorDetection>& target,
                                    double capture_time_s) {
  AimCommand command;
  const double quaternion_norm_sq =
      static_cast<double>(state.gimbal_quaternion.w) * state.gimbal_quaternion.w +
      static_cast<double>(state.gimbal_quaternion.x) * state.gimbal_quaternion.x +
      static_cast<double>(state.gimbal_quaternion.y) * state.gimbal_quaternion.y +
      static_cast<double>(state.gimbal_quaternion.z) * state.gimbal_quaternion.z;
  const bool quaternion_usable = std::isfinite(quaternion_norm_sq) && quaternion_norm_sq > 1e-6;
  if (state.mode != Mode::kAutoAim || !state.attitude_valid || !quaternion_usable || !target) {
    if (last_target_time_s_ < 0.0 || capture_time_s - last_target_time_s_ > config_.lost_target_hold_s) {
      reset();
    }
    return command;
  }
  const double x = (target->center.x - config_.intrinsics.cx) / config_.intrinsics.fx;
  const double y = (target->center.y - config_.intrinsics.cy) / config_.intrinsics.fy;
  command.yaw_relative_rad = static_cast<float>(std::atan(x));
  command.pitch_relative_rad = static_cast<float>(-std::atan(y));
  command.target_valid = true;
  if (previous_command_ && capture_time_s > previous_time_s_) {
    const double dt = capture_time_s - previous_time_s_;
    command.yaw_velocity_rad_s = static_cast<float>(clamp(
        (command.yaw_relative_rad - previous_command_->yaw_relative_rad) / dt,
        -config_.max_yaw_rate_rad_s, config_.max_yaw_rate_rad_s));
    command.pitch_velocity_rad_s = static_cast<float>(clamp(
        (command.pitch_relative_rad - previous_command_->pitch_relative_rad) / dt,
        -config_.max_pitch_rate_rad_s, config_.max_pitch_rate_rad_s));
  }
  previous_command_ = command;
  previous_time_s_ = capture_time_s;
  last_target_time_s_ = capture_time_s;
  return command;
}

}  // namespace infantry_aim

