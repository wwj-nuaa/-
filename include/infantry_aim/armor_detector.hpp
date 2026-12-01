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

// Exactly one implementation is linked into armor_detector.  Select it when
// configuring CMake with -DINFANTRY_AIM_DETECTOR=..., not at runtime.
std::unique_ptr<ArmorDetector> make_armor_detector(const AppConfig& config);

// A build-time label for logs and tests.  It makes the selected implementation
// observable without leaking its implementation type into the main pipeline.
const char* detector_build_kind();

}  // namespace infantry_aim

