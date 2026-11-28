#include <exception>
#include <iostream>

#include "infantry_aim/hik_camera.hpp"

int main() {
  try {
    infantry_aim::CameraConfig config;
    infantry_aim::HikCamera camera(config);
    camera.open();
    const cv::Mat image = camera.grab_bgr(1000);
    if (image.empty()) {
      std::cerr << "MVS returned an empty image\n";
      return 1;
    }
    std::cout << "frame=" << image.cols << "x" << image.rows << " channels=" << image.channels() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

