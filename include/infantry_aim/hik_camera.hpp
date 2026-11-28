#pragma once

#include <memory>

#include <opencv2/core.hpp>

#include "infantry_aim/config.hpp"

namespace infantry_aim {

class HikCamera {
 public:
  explicit HikCamera(CameraConfig config);
  HikCamera(const HikCamera&) = delete;
  HikCamera& operator=(const HikCamera&) = delete;
  ~HikCamera();

  void open();
  cv::Mat grab_bgr(int timeout_ms);

 private:
  struct Implementation;
  std::unique_ptr<Implementation> implementation_;
  CameraConfig config_;
};

}  // namespace infantry_aim

