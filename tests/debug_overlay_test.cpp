#include <cassert>
#include <optional>

#include <opencv2/core.hpp>

#include "infantry_aim/debug_overlay.hpp"

int main() {
  cv::Mat image(120, 320, CV_8UC3, cv::Scalar::all(0));
  infantry_aim::ArmorDetection armor;
  armor.center = {160.0F, 80.0F};
  armor.corners = {cv::Point2f{140.0F, 70.0F}, cv::Point2f{180.0F, 70.0F},
                   cv::Point2f{180.0F, 90.0F}, cv::Point2f{140.0F, 90.0F}};
  infantry_aim::AimCommand command;
  command.target_valid = true;
  infantry_aim::draw_debug_overlay(image, armor, armor, command);
  assert(cv::countNonZero(image.reshape(1)) > 0);
}

