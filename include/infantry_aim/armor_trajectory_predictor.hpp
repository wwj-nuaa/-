#pragma once

#include <optional>

#include "infantry_aim/config.hpp"
#include "infantry_aim/types.hpp"

namespace infantry_aim {

// Alpha-beta filter in image coordinates. It predicts only the observed armor
// center and preserves the detector's corners by translating them equally.
class ArmorTrajectoryPredictor {
 public:
  explicit ArmorTrajectoryPredictor(PredictorConfig config);

  std::optional<ArmorDetection> update(const std::optional<ArmorDetection>& measurement,
                                       double timestamp_s);
  void reset();

 private:
  std::optional<ArmorDetection> predict_target() const;

  PredictorConfig config_;
  ArmorDetection latest_armor_;
  cv::Point2f position_;
  cv::Point2f velocity_px_s_;
  double last_update_time_s_ = 0.0;
  double last_measurement_time_s_ = 0.0;
  bool initialized_ = false;
};

}  // namespace infantry_aim

