#include <cassert>
#include <cmath>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "infantry_aim/target_selector.hpp"

namespace {

using infantry_aim::ArmorDetection;
using infantry_aim::TargetSelector;
using infantry_aim::TargetSelectorConfig;

ArmorDetection armor(float x, float y, float confidence) {
  ArmorDetection detection;
  detection.center = {x, y};
  detection.corners = {cv::Point2f{x - 20.0F, y - 10.0F}, cv::Point2f{x + 20.0F, y - 10.0F},
                       cv::Point2f{x + 20.0F, y + 10.0F}, cv::Point2f{x - 20.0F, y + 10.0F}};
  detection.confidence = confidence;
  return detection;
}

TargetSelectorConfig test_config() {
  TargetSelectorConfig config;
  config.center_weight = 0.7;
  config.confidence_weight = 0.3;
  config.acquire_score_threshold = 0.2;
  config.acquire_confirm_frames = 2;
  config.candidate_stability_distance_px = 80.0;
  config.association_gate_base_px = 60.0;
  config.association_gate_speed_factor = 0.0;
  config.association_gate_size_factor = 0.0;
  return config;
}

void near(float actual, float expected) {
  assert(std::abs(actual - expected) < 1e-3F);
}

const cv::Size kImage(1000, 1000);

void acquire(TargetSelector& selector, const ArmorDetection& target) {
  const auto first = selector.select({target}, kImage, std::nullopt);
  assert(!first.measurement);
  const auto second = selector.select({target}, kImage, std::nullopt);
  assert(second.measurement);
  near(second.measurement->center.x, target.center.x);
  near(second.measurement->center.y, target.center.y);
  assert(second.reset_predictor);
  assert(second.reset_controller);
}

void test_lock_keeps_nearest_target() {
  TargetSelector selector(test_config(), 160.0);
  acquire(selector, armor(500.0F, 500.0F, 0.8F));

  // A higher-confidence target inside the association gate must not steal the
  // lock from the detection nearest the prediction.
  const auto current = armor(500.0F, 500.0F, 0.5F);
  const auto challenger = armor(520.0F, 500.0F, 0.99F);
  const auto predicted = armor(500.0F, 500.0F, 0.5F);
  const auto kept = selector.select({challenger, current}, kImage, predicted);
  assert(kept.measurement);
  near(kept.measurement->center.x, 500.0F);
  assert(!kept.reset_predictor);
  assert(!kept.reset_controller);
}

void test_associates_nearest_within_gate() {
  TargetSelector selector(test_config(), 160.0);
  acquire(selector, armor(500.0F, 500.0F, 0.8F));

  const auto predicted = armor(500.0F, 500.0F, 0.8F);
  const auto nearest = armor(505.0F, 500.0F, 0.4F);
  const auto other = armor(540.0F, 500.0F, 0.99F);
  const auto selected = selector.select({other, nearest}, kImage, predicted);
  assert(selected.measurement);
  near(selected.measurement->center.x, 505.0F);
}

void test_holds_through_short_miss() {
  TargetSelector selector(test_config(), 160.0);
  acquire(selector, armor(500.0F, 500.0F, 0.8F));

  const auto predicted = armor(500.0F, 500.0F, 0.8F);
  const auto far_target = armor(800.0F, 500.0F, 0.99F);
  const auto missed = selector.select({far_target}, kImage, predicted);
  assert(!missed.measurement);
  assert(!missed.reset_predictor);
  assert(!missed.reset_controller);

  const auto recovered = selector.select({armor(500.0F, 500.0F, 0.8F)}, kImage, predicted);
  assert(recovered.measurement);
  near(recovered.measurement->center.x, 500.0F);
  assert(!recovered.reset_predictor);
  assert(!recovered.reset_controller);
}

void test_lock_expiration_reacquires() {
  TargetSelector selector(test_config(), 160.0);
  acquire(selector, armor(500.0F, 500.0F, 0.8F));

  const auto new_target = armor(400.0F, 500.0F, 0.8F);
  const auto expired = selector.select({new_target}, kImage, std::nullopt);
  assert(!expired.measurement);
  assert(expired.reset_predictor);
  assert(expired.reset_controller);

  const auto reacquired = selector.select({new_target}, kImage, std::nullopt);
  assert(reacquired.measurement);
  near(reacquired.measurement->center.x, 400.0F);
  assert(reacquired.reset_predictor);
  assert(reacquired.reset_controller);
}

void test_candidate_must_be_stable() {
  TargetSelector selector(test_config(), 160.0);
  const auto left = armor(300.0F, 500.0F, 0.8F);
  const auto right = armor(700.0F, 500.0F, 0.8F);

  const auto first = selector.select({left}, kImage, std::nullopt);
  assert(!first.measurement);
  const auto moved = selector.select({right}, kImage, std::nullopt);
  assert(!moved.measurement);
  const auto acquired = selector.select({right}, kImage, std::nullopt);
  assert(acquired.measurement);
  near(acquired.measurement->center.x, 700.0F);
}

void test_score_threshold_rejects_low_quality() {
  auto config = test_config();
  config.acquire_score_threshold = 0.5;
  TargetSelector selector(config, 160.0);
  const auto corner = armor(0.0F, 0.0F, 0.1F);
  for (int frame = 0; frame < 5; ++frame) {
    const auto selection = selector.select({corner}, kImage, std::nullopt);
    assert(!selection.measurement);
  }
}

}  // namespace

int main() {
  test_lock_keeps_nearest_target();
  test_associates_nearest_within_gate();
  test_holds_through_short_miss();
  test_lock_expiration_reacquires();
  test_candidate_must_be_stable();
  test_score_threshold_rejects_low_quality();
  return 0;
}
