#pragma once

#include <memory>
#include <vector>

#include <opencv2/core.hpp>

#include "infantry_aim/config.hpp"
#include "infantry_aim/types.hpp"

namespace infantry_aim {

class ArmorDetector {
 public:
  virtual ~ArmorDetector() = default;
  virtual std::vector<ArmorDetection> detect(const cv::Mat& bgr_image) = 0;
};

std::unique_ptr<ArmorDetector> make_traditional_armor_detector(const DetectorConfig& config);

}  // namespace infantry_aim

