#include <array>
#include <atomic>
#include <chrono>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/armor_trajectory_predictor.hpp"
#include "infantry_aim/config.hpp"
#include "infantry_aim/gimbal_controller.hpp"
#include "infantry_aim/hik_camera.hpp"
#include "infantry_aim/protocol.hpp"
#include "infantry_aim/serial_port.hpp"
#include "infantry_aim/target_selector.hpp"

namespace {

double steady_seconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

class LatestState {
 public:
  void set(const infantry_aim::VisionState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = state;
  }

  infantry_aim::VisionState get() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

 private:
  mutable std::mutex mutex_;
  infantry_aim::VisionState state_;
};

void receive_controller_packets(infantry_aim::SerialPort& port, LatestState& latest,
                                std::atomic_bool& stop) {
  infantry_aim::PacketParser parser;
  std::array<std::uint8_t, 256> buffer{};
  while (!stop.load()) {
    const std::size_t count = port.read(buffer.data(), buffer.size(), 20);
    for (std::size_t index = 0; index < count; ++index) {
      if (const auto state = parser.push(buffer[index])) latest.set(*state);
    }
  }
}

int run(const std::string& configuration_path) {
  const infantry_aim::AppConfig config = infantry_aim::load_config(configuration_path);
  infantry_aim::SerialPort serial;
  serial.open(config.serial.device, config.serial.baud_rate);
  infantry_aim::HikCamera camera(config.camera);
  camera.open();
  std::unique_ptr<infantry_aim::ArmorDetector> detector =
      infantry_aim::make_armor_detector(config);
  std::cout << "Armor detector: " << infantry_aim::detector_build_kind() << '\n';
  infantry_aim::ArmorTrajectoryPredictor predictor(config.predictor);
  infantry_aim::TargetSelector selector(config.selector,
                                        config.predictor.max_match_distance_px);
  infantry_aim::GimbalController controller(config.controller);
  LatestState latest_state;
  std::atomic_bool stop{false};
  std::thread receiver(receive_controller_packets, std::ref(serial), std::ref(latest_state),
                       std::ref(stop));

  try {
    while (true) {
      const infantry_aim::VisionState state = latest_state.get();
      infantry_aim::AimCommand command;
      if (state.data_valid && state.mode == infantry_aim::Mode::kAutoAim) {
        const cv::Mat image = camera.grab_bgr(100);
        const double capture_time_s = steady_seconds();
        const auto detections = detector->detect(image);
        const std::optional<infantry_aim::ArmorDetection> match_prediction =
            predictor.match_prediction(capture_time_s);
        const infantry_aim::TargetSelection selection =
            selector.select(detections, image.size(), match_prediction);
        if (selection.reset_predictor) predictor.reset();
        if (selection.reset_controller) controller.reset();
        const std::optional<infantry_aim::ArmorDetection> predicted_target =
            predictor.update(selection.measurement, capture_time_s);
        command = controller.update(state, predicted_target, capture_time_s);
      } else {
        selector.reset();
        predictor.reset();
        controller.reset();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      const std::vector<std::uint8_t> packet = infantry_aim::encode_aim_command(command);
      serial.write_all(packet.data(), packet.size());
    }
  } catch (...) {
    stop.store(true);
    receiver.join();
    throw;
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3 || std::string(argv[1]) != "--config") {
    std::cerr << "Usage: infantry_auto_aim --config configs/infantry.yaml\n";
    return 2;
  }
  try {
    return run(argv[2]);
  } catch (const std::exception& error) {
    std::cerr << "infantry_auto_aim: " << error.what() << '\n';
    return 1;
  }
}

