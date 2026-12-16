#include <cassert>
#include <filesystem>
#include <fstream>
#include <string>

#include "visual_csv_export.hpp"

int main() {
  visual_test::CsvFrame frame;
  frame.timestamp_s = 1.25;
  frame.detection_count = 3;
  infantry_aim::ArmorDetection selected;
  selected.center = {135.5F, 110.25F};
  selected.confidence = 0.9F;
  frame.selected = selected;
  infantry_aim::ArmorDetection predicted;
  predicted.center = {136.0F, 111.0F};
  frame.predicted = predicted;
  frame.command.yaw_relative_rad = 0.1F;
  frame.command.pitch_relative_rad = 0.2F;
  frame.command.yaw_velocity_rad_s = 0.3F;
  frame.command.pitch_velocity_rad_s = 0.4F;
  frame.command.target_valid = true;

  visual_test::CsvFrame empty;
  empty.timestamp_s = 2.0;

  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / "infantry_aim_csv_export_test.csv";
  std::filesystem::remove(path);
  {
    visual_test::CsvExporter exporter(path.string());
    exporter.write(frame);
    exporter.write(empty);
  }

  std::ifstream input(path);
  assert(input);
  std::string line;
  assert(std::getline(input, line));
  assert(line ==
         "timestamp_s,detection_count,selected_confidence,center_x,center_y,"
         "predicted_x,predicted_y,yaw_rad,pitch_rad,yaw_rate_rad_s,"
         "pitch_rate_rad_s,target_valid");
  assert(std::getline(input, line));
  assert(line == "1.250000,3,0.900000,135.500000,110.250000,136.000000,111.000000,"
                 "0.100000,0.200000,0.300000,0.400000,1");
  assert(std::getline(input, line));
  assert(line == "2.000000,0,,,,,,0.000000,0.000000,0.000000,0.000000,0");
  assert(!std::getline(input, line));
  std::filesystem::remove(path);
}
