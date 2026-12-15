#include "infantry_aim/armor_trajectory_predictor.hpp"

#include <algorithm>
#include <cmath>

namespace infantry_aim {

ArmorTrajectoryPredictor::ArmorTrajectoryPredictor(PredictorConfig config) : config_(config) {}

void ArmorTrajectoryPredictor::reset() {
  initialized_ = false;
  position_ = {};
  velocity_px_s_ = {};
  last_update_time_s_ = 0.0;
  last_measurement_time_s_ = 0.0;
}

std::optional<ArmorDetection> ArmorTrajectoryPredictor::predict_target() const {
  if (!initialized_) return std::nullopt;
  ArmorDetection predicted = latest_armor_;
  const cv::Point2f future_center =
      position_ + velocity_px_s_ * static_cast<float>(config_.prediction_delay_s);
  const cv::Point2f translation = future_center - latest_armor_.center;
  predicted.center = future_center;
  for (cv::Point2f& corner : predicted.corners) corner += translation;
  return predicted;
}

std::optional<ArmorDetection> ArmorTrajectoryPredictor::match_prediction(
    double timestamp_s) const {
  if (!initialized_ || !std::isfinite(timestamp_s)) return std::nullopt;
  if (timestamp_s - last_measurement_time_s_ > config_.max_lost_s) return std::nullopt;
  const double elapsed_s = std::max(0.0, timestamp_s - last_update_time_s_);
  ArmorDetection predicted = latest_armor_;
  const cv::Point2f predicted_center =
      position_ + velocity_px_s_ * static_cast<float>(elapsed_s);
  const cv::Point2f translation = predicted_center - latest_armor_.center;
  predicted.center = predicted_center;
  for (cv::Point2f& corner : predicted.corners) corner += translation;
  return predicted;
}

std::optional<ArmorDetection> ArmorTrajectoryPredictor::update(
    const std::optional<ArmorDetection>& measurement, double timestamp_s) {
  if (!std::isfinite(timestamp_s)) {
    reset();
    return std::nullopt;
  }
  if (!initialized_) {
    if (!measurement) return std::nullopt;
    latest_armor_ = *measurement;
    position_ = measurement->center;
    velocity_px_s_ = {};
    last_update_time_s_ = timestamp_s;
    last_measurement_time_s_ = timestamp_s;
    initialized_ = true;
    return predict_target();
  }

  const double elapsed_s = timestamp_s - last_update_time_s_;
  if (elapsed_s <= 0.0 || !std::isfinite(elapsed_s)) {
    reset();
    return measurement ? update(measurement, timestamp_s) : std::nullopt;
  }
  position_ += velocity_px_s_ * static_cast<float>(elapsed_s);
  last_update_time_s_ = timestamp_s;

  if (!measurement) {
    if (timestamp_s - last_measurement_time_s_ > config_.max_lost_s) {
      reset();
      return std::nullopt;
    }
    return predict_target();
  }

  const cv::Point2f residual = measurement->center - position_;
  if (cv::norm(residual) > config_.max_match_distance_px) {
    // A distant detection is likely a different armor. Start a new track so
    // its velocity cannot contaminate the new target.
    reset();
    return update(measurement, timestamp_s);
  }
  position_ += residual * static_cast<float>(config_.alpha);
  velocity_px_s_ += residual * static_cast<float>(config_.beta / elapsed_s);
  latest_armor_ = *measurement;
  const cv::Point2f measurement_to_filtered = position_ - measurement->center;
  for (cv::Point2f& corner : latest_armor_.corners) corner += measurement_to_filtered;
  latest_armor_.center = position_;
  last_measurement_time_s_ = timestamp_s;
  return predict_target();
}

}  // namespace infantry_aim

