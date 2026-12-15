#pragma once

#include <optional>
#include <vector>

#include "infantry_aim/config.hpp"
#include "infantry_aim/types.hpp"

namespace infantry_aim {

struct TargetSelection {
  std::optional<ArmorDetection> measurement;
  bool reset_predictor = false;
  bool reset_controller = false;
};

// Selects one armor detection from all detections in a frame.  A locked target
// is associated with the detection nearest the predictor's current (not
// delayed) prediction; confidence is not used to prefer a different target.
class TargetSelector {
 public:
  TargetSelector(TargetSelectorConfig config, double max_association_distance_px);

  TargetSelection select(const std::vector<ArmorDetection>& detections, cv::Size image_size,
                         const std::optional<ArmorDetection>& match_prediction);
  void reset();

 private:
  double detection_score(const ArmorDetection& detection, cv::Size image_size) const;
  double association_gate(const ArmorDetection& prediction) const;
  static double armor_size_px(const ArmorDetection& detection);

  TargetSelectorConfig config_;
  double max_association_distance_px_ = 0.0;
  bool locked_ = false;
  ArmorDetection locked_armor_;
  bool has_candidate_ = false;
  cv::Point2f candidate_center_{};
  int candidate_frames_ = 0;
};

}  // namespace infantry_aim
