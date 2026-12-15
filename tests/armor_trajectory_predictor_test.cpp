#include <cassert>
#include <cmath>
#include <optional>

#include "infantry_aim/armor_trajectory_predictor.hpp"

namespace {

infantry_aim::ArmorDetection armor(float x, float y) {
  infantry_aim::ArmorDetection detection;
  detection.center = {x, y};
  detection.corners = {cv::Point2f{x - 5.0F, y - 2.0F}, cv::Point2f{x + 5.0F, y - 2.0F},
                       cv::Point2f{x + 5.0F, y + 2.0F}, cv::Point2f{x - 5.0F, y + 2.0F}};
  detection.confidence = 1.0F;
  return detection;
}

void near(float actual, float expected) {
  assert(std::abs(actual - expected) < 1e-4F);
}

}  // namespace

int main() {
  infantry_aim::PredictorConfig config;
  config.prediction_delay_s = 0.05;
  config.max_lost_s = 0.10;
  config.alpha = 1.0;
  config.beta = 1.0;
  config.max_match_distance_px = 50.0;
  infantry_aim::ArmorTrajectoryPredictor predictor(config);

  const auto first = predictor.update(armor(100.0F, 40.0F), 1.0);
  assert(first);
  near(first->center.x, 100.0F);
  const auto second = predictor.update(armor(110.0F, 40.0F), 1.1);
  assert(second);
  near(second->center.x, 115.0F);
  near(second->corners[0].x, 110.0F);
  const auto match_at_capture = predictor.match_prediction(1.1);
  assert(match_at_capture);
  near(match_at_capture->center.x, 110.0F);
  const auto match_before_next_frame = predictor.match_prediction(1.15);
  assert(match_before_next_frame);
  near(match_before_next_frame->center.x, 115.0F);

  const auto lost = predictor.update(std::nullopt, 1.15);
  assert(lost);
  near(lost->center.x, 120.0F);
  assert(predictor.match_prediction(1.15));
  assert(!predictor.match_prediction(1.21));
  assert(!predictor.update(std::nullopt, 1.26));

  const auto restarted = predictor.update(armor(50.0F, 30.0F), 2.0);
  assert(restarted);
  const auto changed_target = predictor.update(armor(200.0F, 30.0F), 2.1);
  assert(changed_target);
  near(changed_target->center.x, 200.0F);
}

