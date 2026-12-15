#include "infantry_aim/target_selector.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace infantry_aim {
namespace {

constexpr double kTieDistancePx = 1.0;

bool finite_center(const cv::Point2f& point) {
  return std::isfinite(point.x) && std::isfinite(point.y);
}

}  // namespace

TargetSelector::TargetSelector(TargetSelectorConfig config, double max_association_distance_px)
    : config_(config), max_association_distance_px_(max_association_distance_px) {}

void TargetSelector::reset() {
  locked_ = false;
  locked_armor_ = {};
  has_candidate_ = false;
  candidate_center_ = {};
  candidate_frames_ = 0;
}

double TargetSelector::armor_size_px(const ArmorDetection& detection) {
  const double width = cv::norm(detection.corners[1] - detection.corners[0]);
  const double height = cv::norm(detection.corners[3] - detection.corners[0]);
  return 0.5 * (width + height);
}

double TargetSelector::detection_score(const ArmorDetection& detection, cv::Size image_size) const {
  if (image_size.width <= 0 || image_size.height <= 0) return 0.0;
  const double radius = 0.5 * std::hypot(static_cast<double>(image_size.width),
                                         static_cast<double>(image_size.height));
  const cv::Point2f image_center(static_cast<float>(image_size.width) * 0.5F,
                                 static_cast<float>(image_size.height) * 0.5F);
  const double distance = cv::norm(detection.center - image_center);
  const double center_quality = radius > 0.0 ? 1.0 - std::min(1.0, distance / radius) : 0.0;
  double confidence = static_cast<double>(detection.confidence);
  if (!std::isfinite(confidence)) confidence = 0.0;
  confidence = std::clamp(confidence, 0.0, 1.0);
  const double weight_sum = config_.center_weight + config_.confidence_weight;
  if (!(weight_sum > 0.0)) return confidence;
  return (config_.center_weight * center_quality + config_.confidence_weight * confidence) /
         weight_sum;
}

double TargetSelector::association_gate(const ArmorDetection& prediction) const {
  const double base = std::min(config_.association_gate_base_px, max_association_distance_px_);
  const double expected_motion = cv::norm(prediction.center - locked_armor_.center);
  const double gate = base + config_.association_gate_speed_factor * expected_motion +
                      config_.association_gate_size_factor * armor_size_px(prediction);
  return std::max(0.0, std::min(gate, max_association_distance_px_));
}

TargetSelection TargetSelector::select(const std::vector<ArmorDetection>& detections,
                                       cv::Size image_size,
                                       const std::optional<ArmorDetection>& match_prediction) {
  TargetSelection selection;
  if (image_size.width <= 0 || image_size.height <= 0) {
    reset();
    selection.reset_predictor = true;
    selection.reset_controller = true;
    return selection;
  }

  if (locked_ && !match_prediction) {
    // The predictor can no longer extrapolate the track.  Drop the lock and
    // start searching; downstream filters must start from a clean state.
    reset();
    selection.reset_predictor = true;
    selection.reset_controller = true;
  }

  if (locked_ && match_prediction) {
    const double gate = association_gate(*match_prediction);
    int matched_index = -1;
    double best_distance = std::numeric_limits<double>::infinity();
    double best_score = -1.0;
    for (std::size_t index = 0; index < detections.size(); ++index) {
      const cv::Point2f delta = detections[index].center - match_prediction->center;
      if (!finite_center(delta)) continue;
      const double distance = cv::norm(delta);
      if (distance > gate) continue;
      const double score = detection_score(detections[index], image_size);
      if (distance < best_distance - kTieDistancePx ||
          (std::abs(distance - best_distance) <= kTieDistancePx && score > best_score)) {
        matched_index = static_cast<int>(index);
        best_distance = distance;
        best_score = score;
      }
    }
    if (matched_index >= 0) {
      locked_armor_ = detections[static_cast<std::size_t>(matched_index)];
      selection.measurement = locked_armor_;
      has_candidate_ = false;
      candidate_frames_ = 0;
      return selection;
    }
    // Hold the lock through short detection gaps while the predictor can still
    // extrapolate.  Switching is allowed only after the predictor expires.
    has_candidate_ = false;
    candidate_frames_ = 0;
    return selection;
  }

  int best_index = -1;
  double best_score = -1.0;
  for (std::size_t index = 0; index < detections.size(); ++index) {
    if (!finite_center(detections[index].center)) continue;
    const double score = detection_score(detections[index], image_size);
    if (score > best_score) {
      best_score = score;
      best_index = static_cast<int>(index);
    }
  }

  if (best_index < 0 || best_score < config_.acquire_score_threshold) {
    has_candidate_ = false;
    candidate_frames_ = 0;
    return selection;
  }

  const ArmorDetection& candidate = detections[static_cast<std::size_t>(best_index)];
  if (has_candidate_ && finite_center(candidate_center_) &&
      cv::norm(candidate.center - candidate_center_) <= config_.candidate_stability_distance_px) {
    ++candidate_frames_;
  } else {
    has_candidate_ = true;
    candidate_center_ = candidate.center;
    candidate_frames_ = 1;
  }

  if (candidate_frames_ >= config_.acquire_confirm_frames) {
    locked_ = true;
    locked_armor_ = candidate;
    has_candidate_ = false;
    candidate_frames_ = 0;
    selection.measurement = locked_armor_;
    selection.reset_predictor = true;
    selection.reset_controller = true;
  }
  return selection;
}

}  // namespace infantry_aim
