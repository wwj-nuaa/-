#include "infantry_aim/armor_detector.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

namespace infantry_aim {
namespace {

bool contains(const std::vector<int>& values, int value) {
  return values.empty() || std::find(values.begin(), values.end(), value) != values.end();
}

class YoloArmorDetector final : public ArmorDetector {
 public:
  explicit YoloArmorDetector(const AppConfig& config)
      : config_(config.detector), yolo_(config.yolo) {
    if (yolo_.model_path.empty())
      throw std::runtime_error("yolo.model_path is required by the selected YOLO detector");
#if defined(INFANTRY_AIM_DETECTOR_YOLO_OPENVINO)
    // readNet accepts OpenVINO IR (.xml with adjacent .bin) as used by XTYF.
    net_ = cv::dnn::readNet(yolo_.model_path);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_INFERENCE_ENGINE);
#else
    net_ = cv::dnn::readNetFromONNX(yolo_.model_path);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
#endif
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
  }

  std::vector<ArmorDetection> detect(const cv::Mat& bgr_image) override {
    if (bgr_image.empty() || bgr_image.type() != CV_8UC3) return {};
    const float scale = std::min(static_cast<float>(yolo_.input_width) / bgr_image.cols,
                                 static_cast<float>(yolo_.input_height) / bgr_image.rows);
    const int resized_width = std::max(1, static_cast<int>(std::round(bgr_image.cols * scale)));
    const int resized_height = std::max(1, static_cast<int>(std::round(bgr_image.rows * scale)));
    cv::Mat resized;
    cv::resize(bgr_image, resized, {resized_width, resized_height});
    cv::Mat letterbox(yolo_.input_height, yolo_.input_width, CV_8UC3, cv::Scalar(114, 114, 114));
    const int pad_x = (yolo_.input_width - resized_width) / 2;
    const int pad_y = (yolo_.input_height - resized_height) / 2;
    resized.copyTo(letterbox(cv::Rect(pad_x, pad_y, resized_width, resized_height)));
    net_.setInput(cv::dnn::blobFromImage(letterbox, 1.0 / 255.0, {}, true, false));
    cv::Mat output = net_.forward();
    return decode(output, scale, pad_x, pad_y, bgr_image.size());
  }

 private:
  std::vector<ArmorDetection> decode(const cv::Mat& output, float scale, int pad_x, int pad_y,
                                     cv::Size original_size) const {
    cv::Mat rows;
    if (output.dims == 3 && output.size[0] == 1) {
      if (output.size[1] < output.size[2]) {
        cv::Mat matrix(output.size[1], output.size[2], CV_32F, const_cast<float*>(output.ptr<float>()));
        cv::transpose(matrix, rows);  // YOLOv8/YOLO11: [1, attributes, candidates]
      } else {
        rows = cv::Mat(output.size[1], output.size[2], CV_32F, const_cast<float*>(output.ptr<float>())).clone();
      }
    } else if (output.dims == 2) {
      rows = output;
    } else {
      throw std::runtime_error("Unsupported ONNX YOLO output shape");
    }
    if (rows.type() != CV_32F || rows.cols < 6) throw std::runtime_error("Unsupported ONNX YOLO output type");

    const std::vector<int>& permitted_classes =
        config_.enemy_color == ArmorColor::kRed ? yolo_.red_class_ids : yolo_.blue_class_ids;
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    for (int row = 0; row < rows.rows; ++row) {
      const float* value = rows.ptr<float>(row);
      // Exported YOLOv5 uses 4 box values + objectness + 80 classes (85
      // columns).  YOLOv8/YOLO11 use 4 box values followed by class scores.
      const bool v5_layout = rows.cols == 85;
      const int class_start = v5_layout ? 5 : 4;
      const float objectness = v5_layout ? value[4] : 1.0F;
      int class_id = 0;
      float class_score = 0.0F;
      for (int column = class_start; column < rows.cols; ++column) {
        if (value[column] > class_score) {
          class_score = value[column];
          class_id = column - class_start;
        }
      }
      const float score = objectness * class_score;
      if (score < yolo_.confidence_threshold || !contains(permitted_classes, class_id)) continue;
      const float x = (value[0] - pad_x) / scale;
      const float y = (value[1] - pad_y) / scale;
      const float width = value[2] / scale;
      const float height = value[3] / scale;
      cv::Rect box(static_cast<int>(std::round(x - width * 0.5F)),
                   static_cast<int>(std::round(y - height * 0.5F)),
                   static_cast<int>(std::round(width)), static_cast<int>(std::round(height)));
      box &= cv::Rect(0, 0, original_size.width, original_size.height);
      if (box.width > 1 && box.height > 1) {
        boxes.push_back(box);
        scores.push_back(score);
      }
    }
    std::vector<int> kept;
    cv::dnn::NMSBoxes(boxes, scores, static_cast<float>(yolo_.confidence_threshold),
                      static_cast<float>(yolo_.nms_iou_threshold), kept);
    std::vector<ArmorDetection> detections;
    detections.reserve(kept.size());
    for (const int index : kept) {
      const cv::Rect& box = boxes[index];
      ArmorDetection armor;
      armor.center = {box.x + box.width * 0.5F, box.y + box.height * 0.5F};
      armor.corners = {cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y)),
                       cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y)),
                       cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y + box.height)),
                       cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y + box.height))};
      armor.confidence = scores[index];
      detections.push_back(armor);
    }
    std::sort(detections.begin(), detections.end(), [](const ArmorDetection& a, const ArmorDetection& b) {
      return a.confidence > b.confidence;
    });
    return detections;
  }

  DetectorConfig config_;
  YoloDetectorConfig yolo_;
  cv::dnn::Net net_;
};

}  // namespace

std::unique_ptr<ArmorDetector> make_selected_yolo_detector(const AppConfig& config) {
  return std::make_unique<YoloArmorDetector>(config);
}

}  // namespace infantry_aim

