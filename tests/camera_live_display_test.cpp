#include <exception>
#include <iostream>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "infantry_aim/hik_camera.hpp"
#include "visual_test_support.hpp"

int main(int argc, char** argv) {
  try {
    const infantry_aim::AppConfig config = visual_test::read_config(argc, argv, 3);
    infantry_aim::HikCamera camera(config.camera);
    camera.open();
    std::cout << "Live view started. Press Esc or Q to exit.\n";
    while (true) {
      cv::Mat image = camera.grab_bgr(100);
      cv::putText(image, "Live camera - Esc/Q to exit", {8, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.65,
                  {255, 255, 255}, 2, cv::LINE_AA);
      cv::imshow("Live camera", image);
      if (visual_test::exit_requested(cv::waitKey(1))) break;
    }
    cv::destroyAllWindows();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "camera_live_display_test: " << error.what() << '\n';
    return 1;
  }
}

