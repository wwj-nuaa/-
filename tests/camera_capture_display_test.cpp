#include <exception>
#include <iostream>

#include <opencv2/highgui.hpp>

#include "infantry_aim/hik_camera.hpp"
#include "visual_test_support.hpp"

int main(int argc, char** argv) {
  try {
    const infantry_aim::AppConfig config = visual_test::read_config(argc, argv, 3);
    infantry_aim::HikCamera camera(config.camera);
    camera.open();
    const cv::Mat image = camera.grab_bgr(1000);
    if (image.empty()) throw std::runtime_error("Camera returned an empty image");
    cv::imshow("Camera capture - press any key", image);
    std::cout << "Captured " << image.cols << "x" << image.rows << " image. Press any key to close.\n";
    cv::waitKey(0);
    cv::destroyAllWindows();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "camera_capture_display_test: " << error.what() << '\n';
    return 1;
  }
}

