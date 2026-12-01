#include "infantry_aim/armor_detector.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace infantry_aim {
namespace {

struct LightBar {
  cv::RotatedRect rectangle;
  cv::Point2f center;
  float length = 0.0F;
  float width = 0.0F;
};

double degrees(double radians) { return radians * 180.0 / CV_PI; }

class TraditionalArmorDetector final : public ArmorDetector {
 public:
  explicit TraditionalArmorDetector(DetectorConfig config) : config_(std::move(config)) {}

  std::vector<ArmorDetection> detect(const cv::Mat& bgr_image) override {
    if (bgr_image.empty() || bgr_image.type() != CV_8UC3) return {};
    cv::Mat color_difference;
    std::vector<cv::Mat> channels;
    cv::split(bgr_image, channels);
    if (config_.enemy_color == ArmorColor::kRed) {
      cv::subtract(channels[2], channels[0], color_difference);
    } else {
      cv::subtract(channels[0], channels[2], color_difference);
    }
    cv::Mat brightness;
    cv::max(channels[0], channels[1], brightness);
    cv::max(brightness, channels[2], brightness);
    cv::Mat color_mask;
    cv::Mat brightness_mask;
    cv::threshold(color_difference, color_mask, config_.color_threshold, 255, cv::THRESH_BINARY);
    cv::threshold(brightness, brightness_mask, config_.brightness_threshold, 255, cv::THRESH_BINARY);
    cv::bitwise_and(color_mask, brightness_mask, color_mask);
    cv::morphologyEx(color_mask, color_mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT, {3, 3}));

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(color_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<LightBar> lights;
    lights.reserve(contours.size());
    for (const auto& contour : contours) {
      if (contour.size() < 5) continue;
      const cv::RotatedRect rectangle = cv::minAreaRect(contour);
      const float long_side = std::max(rectangle.size.height, rectangle.size.width);
      const float short_side = std::min(rectangle.size.height, rectangle.size.width);
      if (short_side <= 0.0F || long_side < config_.min_light_height_px ||
          long_side / short_side < config_.min_light_aspect_ratio) continue;
      double angle = rectangle.angle;
      if (rectangle.size.width > rectangle.size.height) angle += 90.0;
      if (std::abs(angle) > 90.0) angle -= std::copysign(180.0, angle);
      if (std::abs(angle) > config_.max_light_angle_deg) continue;
      lights.push_back({rectangle, rectangle.center, long_side, short_side});
    }

    std::sort(lights.begin(), lights.end(), [](const LightBar& a, const LightBar& b) {
      return a.center.x < b.center.x;
    });
    std::vector<ArmorDetection> results;
    for (std::size_t left = 0; left < lights.size(); ++left) {
      for (std::size_t right = left + 1; right < lights.size(); ++right) {
        const LightBar& a = lights[left];
        const LightBar& b = lights[right];
        const double average_length = (a.length + b.length) / 2.0;
        const double spacing = cv::norm(a.center - b.center);
        const double ratio = spacing / average_length;
        const double height_ratio = std::max(a.length, b.length) / std::min(a.length, b.length);
        const double pair_angle = std::abs(degrees(std::atan2(b.center.y - a.center.y, b.center.x - a.center.x)));
        if (ratio < config_.min_pair_ratio || ratio > config_.max_pair_ratio ||
            height_ratio > 1.5 || pair_angle > config_.max_pair_angle_deg) continue;
        const cv::Point2f midpoint = (a.center + b.center) * 0.5F;
        const float half_width = static_cast<float>(spacing * 0.5);
        const float half_height = static_cast<float>(average_length * 0.5);
        ArmorDetection armor;
        armor.center = midpoint;
        armor.corners = {cv::Point2f(midpoint.x - half_width, midpoint.y - half_height),
                          cv::Point2f(midpoint.x + half_width, midpoint.y - half_height),
                          cv::Point2f(midpoint.x + half_width, midpoint.y + half_height),
                          cv::Point2f(midpoint.x - half_width, midpoint.y + half_height)};
        armor.confidence = static_cast<float>(1.0 / (1.0 + pair_angle / 10.0 + std::abs(height_ratio - 1.0)));
        results.push_back(armor);
      }
    }
    std::sort(results.begin(), results.end(), [](const ArmorDetection& a, const ArmorDetection& b) {
      return a.confidence > b.confidence;
    });
    return results;
  }

 private:
  DetectorConfig config_;
};

}  // namespace

std::unique_ptr<ArmorDetector> make_selected_traditional_bgr_detector(const DetectorConfig& config) {
  return std::make_unique<TraditionalArmorDetector>(config);
}

}  // namespace infantry_aim

