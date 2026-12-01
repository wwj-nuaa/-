#include "infantry_aim/armor_detector.hpp"

#include <memory>

namespace infantry_aim {

#if defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_BGR)
std::unique_ptr<ArmorDetector> make_selected_traditional_bgr_detector(const DetectorConfig& config);
#elif defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_HSV)
std::unique_ptr<ArmorDetector> make_selected_traditional_hsv_detector(const DetectorConfig& config);
#elif defined(INFANTRY_AIM_DETECTOR_YOLO_OPENCV_DNN) || defined(INFANTRY_AIM_DETECTOR_YOLO_OPENVINO)
std::unique_ptr<ArmorDetector> make_selected_yolo_detector(const AppConfig& config);
#else
#error "No detector implementation selected by CMake"
#endif

std::unique_ptr<ArmorDetector> make_armor_detector(const AppConfig& config) {
#if defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_BGR)
  return make_selected_traditional_bgr_detector(config.detector);
#elif defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_HSV)
  return make_selected_traditional_hsv_detector(config.detector);
#else
  return make_selected_yolo_detector(config);
#endif
}

const char* detector_build_kind() {
#if defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_BGR)
  return "TRADITIONAL_BGR";
#elif defined(INFANTRY_AIM_DETECTOR_TRADITIONAL_HSV)
  return "TRADITIONAL_HSV";
#elif defined(INFANTRY_AIM_DETECTOR_YOLO_OPENCV_DNN)
  return "YOLO_OPENCV_DNN";
#else
  return "YOLO_OPENVINO";
#endif
}

}  // namespace infantry_aim

