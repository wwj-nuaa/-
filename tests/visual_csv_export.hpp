#pragma once

#include <cstddef>
#include <fstream>
#include <iomanip>
#include <ios>
#include <locale>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>

#include "infantry_aim/types.hpp"

namespace visual_test {

struct CsvFrame {
  double timestamp_s = 0.0;
  std::size_t detection_count = 0;
  std::optional<infantry_aim::ArmorDetection> selected;
  std::optional<infantry_aim::ArmorDetection> predicted;
  infantry_aim::AimCommand command;
};

inline void write_csv_header(std::ostream& output) {
  output << "timestamp_s,detection_count,selected_confidence,center_x,center_y,"
            "predicted_x,predicted_y,yaw_rad,pitch_rad,yaw_rate_rad_s,"
            "pitch_rate_rad_s,target_valid\n";
}

inline void write_optional_field(std::ostream& output, bool present, float value) {
  if (present) output << value;
  output << ',';
}

inline void write_csv_row(std::ostream& output, const CsvFrame& frame) {
  output << frame.timestamp_s << ',' << frame.detection_count << ',';
  const bool has_selected = frame.selected.has_value();
  write_optional_field(output, has_selected,
                       has_selected ? frame.selected->confidence : 0.0F);
  write_optional_field(output, has_selected,
                       has_selected ? frame.selected->center.x : 0.0F);
  write_optional_field(output, has_selected,
                       has_selected ? frame.selected->center.y : 0.0F);
  const bool has_predicted = frame.predicted.has_value();
  write_optional_field(output, has_predicted,
                       has_predicted ? frame.predicted->center.x : 0.0F);
  write_optional_field(output, has_predicted,
                       has_predicted ? frame.predicted->center.y : 0.0F);
  output << frame.command.yaw_relative_rad << ',' << frame.command.pitch_relative_rad << ','
         << frame.command.yaw_velocity_rad_s << ',' << frame.command.pitch_velocity_rad_s << ','
         << (frame.command.target_valid ? 1 : 0) << '\n';
}

class CsvExporter {
 public:
  explicit CsvExporter(const std::string& path)
      : output_(path, std::ios::out | std::ios::trunc) {
    if (!output_) throw std::runtime_error("Cannot open CSV output: " + path);
    output_.imbue(std::locale::classic());
    output_ << std::fixed << std::setprecision(6);
    write_csv_header(output_);
  }

  void write(const CsvFrame& frame) {
    write_csv_row(output_, frame);
    if (!output_) throw std::runtime_error("Failed to write CSV output");
  }

  void flush() { output_.flush(); }

 private:
  std::ofstream output_;
};

}  // namespace visual_test
