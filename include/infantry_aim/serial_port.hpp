#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace infantry_aim {

class SerialPort {
 public:
  SerialPort() = default;
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;
  ~SerialPort();

  void open(const std::string& device, int baud_rate);
  std::size_t read(std::uint8_t* destination, std::size_t capacity, int timeout_ms);
  void write_all(const std::uint8_t* source, std::size_t size);
  bool is_open() const { return fd_ >= 0; }

 private:
  int fd_ = -1;
};

}  // namespace infantry_aim

