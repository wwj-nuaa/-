#include <exception>
#include <iostream>
#include <memory>

#include <opencv2/highgui.hpp>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/debug_overlay.hpp"
#include "infantry_aim/gimbal_controller.hpp"
#include "visual_test_support.hpp"

int main(int argc, char** argv) {
  try {
    const infantry_aim::AppConfig config = visual_test::read_config(argc, argv, 4);
    const auto paths = visual_test::image_paths(argv[3]);
    std::unique_ptr<infantry_aim::ArmorDetector> detector =
        infantry_aim::make_traditional_armor_detector(config.detector);
    infantry_aim::GimbalController controller(config.controller);
    const infantry_aim::VisionState state = visual_test::valid_auto_aim_state();
    std::cout << "Loaded " << paths.size() << " image(s). Press Space/N for next, Esc/Q to exit.\n";
    for (const auto& path : paths) {
      cv::Mat image = cv::imread(path.string(), cv::IMREAD_COLOR);
      if (image.empty()) {
        std::cerr << "Skipping unreadable image: " << path << '\n';
        continue;
      }
      const auto current = visual_test::best_detection(*detector, image);
      const infantry_aim::AimCommand command =
          controller.update(state, current, visual_test::steady_seconds());
      infantry_aim::draw_debug_overlay(image, current, std::nullopt, command);
      infantry_aim::draw_status(image, path.filename().string() + " - Space/N next, Esc/Q exit");
      cv::imshow("Offline current-frame armor detector", image);
      while (true) {
        const int key = cv::waitKey(0);
        if (visual_test::exit_requested(key)) {
          cv::destroyAllWindows();
          return 0;
        }
        if (key == ' ' || key == 'n' || key == 'N') break;
      }
    }
    cv::destroyAllWindows();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "offline_image_detector_test: " << error.what() << '\n';
    return 1;
  }
}

