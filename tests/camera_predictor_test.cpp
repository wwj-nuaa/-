#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/highgui.hpp>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/armor_trajectory_predictor.hpp"
#include "infantry_aim/debug_overlay.hpp"
#include "infantry_aim/gimbal_controller.hpp"
#include "infantry_aim/hik_camera.hpp"
#include "infantry_aim/target_selector.hpp"
#include "visual_csv_export.hpp"
#include "visual_test_support.hpp"

int main(int argc, char** argv) {
  try {
    const std::string usage = "Use --config configs/infantry.yaml [--csv OUT.csv]";
    if (argc < 3 || std::string(argv[1]) != "--config") {
      throw std::runtime_error(usage);
    }
    const std::string csv_path = visual_test::optional_csv_path(argc, argv, 3, usage);
    const infantry_aim::AppConfig config = infantry_aim::load_config(argv[2]);
    infantry_aim::HikCamera camera(config.camera);
    camera.open();
    std::unique_ptr<visual_test::CsvExporter> csv;
    if (!csv_path.empty()) csv = std::make_unique<visual_test::CsvExporter>(csv_path);
    std::unique_ptr<infantry_aim::ArmorDetector> detector =
        infantry_aim::make_armor_detector(config);
    infantry_aim::ArmorTrajectoryPredictor predictor(config.predictor);
    infantry_aim::TargetSelector selector(config.selector, config.predictor.max_match_distance_px);
    infantry_aim::GimbalController controller(config.controller);
    const infantry_aim::VisionState state = visual_test::valid_auto_aim_state();
    std::cout << "Prediction detector started. Green is current, yellow is predicted. Press Esc or Q to exit.\n";
    if (csv) std::cout << "Writing live per-frame CSV to " << csv_path << '\n';
    const double start_time_s = visual_test::steady_seconds();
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
      if (csv) {
        visual_test::CsvFrame frame;
        frame.timestamp_s = timestamp_s - start_time_s;
        frame.detection_count = detections.size();
        frame.selected = selection.measurement;
        frame.predicted = predicted;
        frame.command = command;
        csv->write(frame);
        csv->flush();
      }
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
