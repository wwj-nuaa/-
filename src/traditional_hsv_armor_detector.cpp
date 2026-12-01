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
};

double degrees(double radians) { return radians * 180.0 / CV_PI; }

class TraditionalHsvArmorDetector final : public ArmorDetector {
 public:
  explicit TraditionalHsvArmorDetector(DetectorConfig config) : config_(std::move(config)) {}

  std::vector<ArmorDetection> detect(const cv::Mat& bgr_image) override {
    if (bgr_image.empty() || bgr_image.type() != CV_8UC3) return {};

    cv::Mat hsv;
    cv::cvtColor(bgr_image, hsv, cv::COLOR_BGR2HSV);
    const int hue_low = config_.enemy_color == ArmorColor::kRed ? 0 : 90;
    const int hue_high = config_.enemy_color == ArmorColor::kRed ? 10 : 130;
    cv::Mat colour_mask;
    cv::inRange(hsv, cv::Scalar(hue_low, config_.color_threshold, config_.brightness_threshold),
                cv::Scalar(hue_high, 255, 255), colour_mask);
    // Red wraps around the HSV hue interval, so also include 170..179.
    if (config_.enemy_color == ArmorColor::kRed) {
      cv::Mat wrapped_red;
      cv::inRange(hsv, cv::Scalar(170, config_.color_threshold, config_.brightness_threshold),
                  cv::Scalar(179, 255, 255), wrapped_red);
      cv::bitwise_or(colour_mask, wrapped_red, colour_mask);
    }
    cv::morphologyEx(colour_mask, colour_mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT, {3, 3}));

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(colour_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<LightBar> lights;
    for (const auto& contour : contours) {
      if (contour.size() < 5) continue;
      const cv::RotatedRect rectangle = cv::minAreaRect(contour);
      const float length = std::max(rectangle.size.height, rectangle.size.width);
      const float width = std::min(rectangle.size.height, rectangle.size.width);
      if (width <= 0.0F || length < config_.min_light_height_px ||
          length / width < config_.min_light_aspect_ratio) continue;
      double angle = rectangle.angle;
      if (rectangle.size.width > rectangle.size.height) angle += 90.0;
      if (std::abs(angle) > 90.0) angle -= std::copysign(180.0, angle);
      if (std::abs(angle) > config_.max_light_angle_deg) continue;
      lights.push_back({rectangle, rectangle.center, length});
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
        const double pair_angle = std::abs(degrees(std::atan2(b.center.y - a.center.y,
                                                               b.center.x - a.center.x)));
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
        armor.confidence = static_cast<float>(1.0 / (1.0 + pair_angle / 10.0 +
                                                       std::abs(height_ratio - 1.0)));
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

std::unique_ptr<ArmorDetector> make_selected_traditional_hsv_detector(const DetectorConfig& config) {
  return std::make_unique<TraditionalHsvArmorDetector>(config);
}

}  // namespace infantry_aim

