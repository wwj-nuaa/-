#include <cassert>
#include <cmath>

#include "infantry_aim/gimbal_controller.hpp"

int main() {
  infantry_aim::ControllerConfig config;
  config.intrinsics = {100.0, 100.0, 50.0, 50.0};
  config.max_yaw_rate_rad_s = 2.0;
  config.max_pitch_rate_rad_s = 2.0;
  infantry_aim::GimbalController controller(config);
  infantry_aim::VisionState state;
  state.mode = infantry_aim::Mode::kAutoAim;
  state.data_valid = true;
  infantry_aim::ArmorDetection target;
  target.center = {150.0F, 25.0F};
  const auto first = controller.update(state, target, 1.0);
  assert(first.target_valid);
  assert(std::abs(first.yaw_relative_rad - static_cast<float>(CV_PI / 4.0)) < 1e-5F);
  assert(std::abs(first.pitch_relative_rad - static_cast<float>(std::atan(0.25))) < 1e-5F);
  const auto second = controller.update(state, target, 1.1);
  assert(std::abs(second.yaw_velocity_rad_s) < 1e-5F);
  state.mode = infantry_aim::Mode::kIdle;
  assert(!controller.update(state, target, 1.2).target_valid);
  state.mode = infantry_aim::Mode::kAutoAim;
  state.data_valid = false;
  assert(!controller.update(state, target, 1.3).target_valid);
  state.data_valid = true;
  state.gimbal_quaternion = {};
  assert(!controller.update(state, target, 1.4).target_valid);
}

