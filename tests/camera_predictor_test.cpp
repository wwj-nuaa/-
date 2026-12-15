#include <exception>
#include <iostream>
#include <memory>

#include <opencv2/highgui.hpp>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/armor_trajectory_predictor.hpp"
#include "infantry_aim/debug_overlay.hpp"
#include "infantry_aim/gimbal_controller.hpp"
#include "infantry_aim/hik_camera.hpp"
#include "infantry_aim/target_selector.hpp"
#include "visual_test_support.hpp"

int main(int argc, char** argv) {
  try {
    const infantry_aim::AppConfig config = visual_test::read_config(argc, argv, 3);
    infantry_aim::HikCamera camera(config.camera);
    camera.open();
    std::unique_ptr<infantry_aim::ArmorDetector> detector =
        infantry_aim::make_armor_detector(config);
    infantry_aim::ArmorTrajectoryPredictor predictor(config.predictor);
    infantry_aim::TargetSelector selector(config.selector, config.predictor.max_match_distance_px);
    infantry_aim::GimbalController controller(config.controller);
    const infantry_aim::VisionState state = visual_test::valid_auto_aim_state();
    std::cout << "Prediction detector started. Green is current, yellow is predicted. Press Esc or Q to exit.\n";
    while (true) {
      cv::Mat image = camera.grab_bgr(100);
      const double timestamp_s = visual_test::steady_seconds();
      const auto detections = detector->detect(image);
      const auto match_prediction = predictor.match_prediction(timestamp_s);
      const auto selection = selector.select(detections, image.size(), match_prediction);
      if (selection.reset_predictor) predictor.reset();
      if (selection.reset_controller) controller.reset();
      const auto predicted = predictor.update(selection.measurement, timestamp_s);
      const infantry_aim::AimCommand command = controller.update(state, predicted, timestamp_s);
      infantry_aim::draw_debug_overlay(image, selection.measurement, predicted, command);
      cv::imshow("Predicted armor detector", image);
      if (visual_test::exit_requested(cv::waitKey(1))) break;
    }
    cv::destroyAllWindows();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "camera_predictor_test: " << error.what() << '\n';
    return 1;
  }
}

