#pragma once

#include <optional>
#include <string>

#include <opencv2/core.hpp>

#include "infantry_aim/types.hpp"

namespace infantry_aim {

void draw_debug_overlay(cv::Mat& image, const std::optional<ArmorDetection>& current,
                        const std::optional<ArmorDetection>& predicted,
                        const AimCommand& command);
void draw_status(cv::Mat& image, const std::string& text);

}  // namespace infantry_aim

