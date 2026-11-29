#include "infantry_aim/debug_overlay.hpp"

#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace infantry_aim {
namespace {

void draw_detection(cv::Mat& image, const ArmorDetection& detection, const cv::Scalar& color,
                    const std::string& label) {
  for (std::size_t index = 0; index < detection.corners.size(); ++index) {
    cv::line(image, detection.corners[index],
             detection.corners[(index + 1) % detection.corners.size()], color, 2);
  }
  cv::circle(image, detection.center, 4, color, cv::FILLED);
  cv::putText(image, label, detection.center + cv::Point2f(6.0F, -6.0F),
              cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
}

std::string coordinate_text(const char* label, const std::optional<ArmorDetection>& detection) {
  if (!detection) return std::string(label) + ": none";
  std::ostringstream output;
  output << std::fixed << std::setprecision(1) << label << ": (" << detection->center.x << ", "
         << detection->center.y << ")";
  return output.str();
}

std::string command_text(const AimCommand& command) {
  std::ostringstream output;
  output << std::fixed << std::setprecision(4)
         << "TX yaw=" << command.yaw_relative_rad << " pitch=" << command.pitch_relative_rad
         << " yaw_rate=" << command.yaw_velocity_rad_s
         << " pitch_rate=" << command.pitch_velocity_rad_s
         << " valid=" << (command.target_valid ? 1 : 0);
  return output.str();
}

}  // namespace

void draw_status(cv::Mat& image, const std::string& text) {
  constexpr int margin = 8;
  int baseline = 0;
  const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
  const int baseline_y = image.rows - margin;
  cv::rectangle(image, {margin - 4, baseline_y - size.height - 5},
                {margin + size.width + 4, baseline_y + baseline + 5}, {0, 0, 0}, cv::FILLED);
  cv::putText(image, text, {margin, baseline_y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, {255, 255, 255},
              1, cv::LINE_AA);
}

void draw_debug_overlay(cv::Mat& image, const std::optional<ArmorDetection>& current,
                        const std::optional<ArmorDetection>& predicted,
                        const AimCommand& command) {
  if (current) draw_detection(image, *current, {0, 255, 0}, "current");
  if (predicted) draw_detection(image, *predicted, {0, 215, 255}, "predicted");
  const std::vector<std::string> lines = {
      coordinate_text("current center", current),
      coordinate_text("predicted center", predicted),
      command_text(command),
  };
  for (std::size_t index = 0; index < lines.size(); ++index) {
    int baseline = 0;
    const cv::Size size = cv::getTextSize(lines[index], cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
    const int top = 8 + static_cast<int>(index) * 28;
    cv::rectangle(image, {4, top}, {size.width + 12, top + size.height + baseline + 8},
                  {0, 0, 0}, cv::FILLED);
    cv::putText(image, lines[index], {8, top + size.height + 2}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                {255, 255, 255}, 1, cv::LINE_AA);
  }
}

}  // namespace infantry_aim

