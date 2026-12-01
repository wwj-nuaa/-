#include <cassert>
#include <string>

#include "infantry_aim/armor_detector.hpp"
#include "infantry_aim/config.hpp"

int main() {
  const infantry_aim::AppConfig config = infantry_aim::load_config("configs/infantry.yaml");
  const std::string selected = infantry_aim::detector_build_kind();
  assert(selected == "TRADITIONAL_BGR" || selected == "TRADITIONAL_HSV" ||
         selected == "YOLO_OPENCV_DNN" || selected == "YOLO_OPENVINO");
  if (selected.find("YOLO") == 0) {
    assert(config.yolo.input_width > 0);
    assert(config.yolo.input_height > 0);
  }
}

