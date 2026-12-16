#include <algorithm>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/armor_trajectory_predictor.hpp"
#include "infantry_aim/debug_overlay.hpp"
#include "infantry_aim/gimbal_controller.hpp"
#include "infantry_aim/target_selector.hpp"
#include "visual_test_support.hpp"
#include "visual_csv_export.hpp"

namespace {

std::string csv_path_from_arguments(int argc, char** argv) {
  std::string path;
  for (int index = 4; index < argc; ++index) {
    if (std::string(argv[index]) != "--csv" || !path.empty() || index + 1 >= argc) {
      throw std::runtime_error(
          "Use --config configs/infantry.yaml VIDEO [--csv OUT.csv]");
    }
    path = argv[++index];
    if (path.empty()) {
      throw std::runtime_error(
          "Use --config configs/infantry.yaml VIDEO [--csv OUT.csv]");
    }
  }
  return path;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 4 || std::string(argv[1]) != "--config") {
      throw std::runtime_error(
          "Use --config configs/infantry.yaml VIDEO [--csv OUT.csv]");
    }
    const std::string csv_path = csv_path_from_arguments(argc, argv);
    const infantry_aim::AppConfig config = infantry_aim::load_config(argv[2]);
    cv::VideoCapture video(argv[3]);
    if (!video.isOpened()) throw std::runtime_error("Cannot open test video");
    std::unique_ptr<visual_test::CsvExporter> csv;
    if (!csv_path.empty()) csv = std::make_unique<visual_test::CsvExporter>(csv_path);
    std::unique_ptr<infantry_aim::ArmorDetector> detector =
        infantry_aim::make_armor_detector(config);
    infantry_aim::ArmorTrajectoryPredictor predictor(config.predictor);
    infantry_aim::TargetSelector selector(config.selector, config.predictor.max_match_distance_px);
    infantry_aim::GimbalController controller(config.controller);
    const infantry_aim::VisionState state = visual_test::valid_auto_aim_state();
    const double fps = video.get(cv::CAP_PROP_FPS);
    const double fallback_frame_period_s = fps > 1.0 ? 1.0 / fps : 1.0 / 30.0;
    std::cout << "Video prediction started. Green is current, yellow is predicted. Esc/Q exits, Space pauses.\n";
    if (csv) std::cout << "Writing per-frame CSV to " << csv_path << '\n';
    bool paused = false;
    std::size_t frame_index = 0;
    while (true) {
      if (!paused) {
        cv::Mat image;
        if (!video.read(image) || image.empty()) break;
        double timestamp_s = video.get(cv::CAP_PROP_POS_MSEC) / 1000.0;
        if (timestamp_s <= 0.0) timestamp_s = frame_index * fallback_frame_period_s;
        const auto detections = detector->detect(image);
        const auto match_prediction = predictor.match_prediction(timestamp_s);
        const auto selection = selector.select(detections, image.size(), match_prediction);
        if (selection.reset_predictor) predictor.reset();
        if (selection.reset_controller) controller.reset();
        const auto predicted = predictor.update(selection.measurement, timestamp_s);
        const infantry_aim::AimCommand command = controller.update(state, predicted, timestamp_s);
        if (csv) {
          visual_test::CsvFrame frame;
          frame.timestamp_s = timestamp_s;
          frame.detection_count = detections.size();
          frame.selected = selection.measurement;
          frame.predicted = predicted;
          frame.command = command;
          csv->write(frame);
        }
        infantry_aim::draw_debug_overlay(image, selection.measurement, predicted, command);
        infantry_aim::draw_status(image, "Offline video - Space pause, Esc/Q exit");
        cv::imshow("Offline predicted armor detector", image);
        ++frame_index;
      }
      const int delay_ms = std::max(1, static_cast<int>(fallback_frame_period_s * 1000.0));
      const int key = cv::waitKey(paused ? 0 : delay_ms);
      if (visual_test::exit_requested(key)) break;
      if (key == ' ') paused = !paused;
    }
    cv::destroyAllWindows();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "offline_video_predictor_test: " << error.what() << '\n';
    return 1;
  }
}
