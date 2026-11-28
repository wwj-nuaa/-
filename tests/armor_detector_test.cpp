#include <cassert>

#include <opencv2/imgproc.hpp>

#include "infantry_aim/armor_detector.hpp"

int main() {
  infantry_aim::DetectorConfig config;
  config.enemy_color = infantry_aim::ArmorColor::kRed;
  config.min_light_height_px = 20.0;
  cv::Mat image(240, 320, CV_8UC3, cv::Scalar::all(0));
  cv::rectangle(image, {90, 70}, {100, 150}, {0, 0, 255}, cv::FILLED);
  cv::rectangle(image, {170, 70}, {180, 150}, {0, 0, 255}, cv::FILLED);
  std::unique_ptr<infantry_aim::ArmorDetector> detector =
      infantry_aim::make_traditional_armor_detector(config);
  const auto armors = detector->detect(image);
  assert(!armors.empty());
  assert(armors.front().confidence > 0.0F);
  assert(cv::norm(armors.front().center - cv::Point2f(135.0F, 110.0F)) < 3.0F);
}

