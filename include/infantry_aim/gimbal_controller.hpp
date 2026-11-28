#pragma once

#include <optional>

#include "infantry_aim/config.hpp"
#include "infantry_aim/types.hpp"

namespace infantry_aim {

class GimbalController {
 public:
  explicit GimbalController(ControllerConfig config);
  AimCommand update(const VisionState& state, const std::optional<ArmorDetection>& target,
                    double capture_time_s);
  void reset();

 private:
  ControllerConfig config_;
  std::optional<AimCommand> previous_command_;
  double previous_time_s_ = 0.0;
  double last_target_time_s_ = -1.0;
};

}  // namespace infantry_aim

