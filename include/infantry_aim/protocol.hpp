#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "infantry_aim/types.hpp"

namespace infantry_aim {

constexpr std::uint8_t kProtocolSof0 = 0xA5;
constexpr std::uint8_t kProtocolSof1 = 0x5A;
constexpr std::uint8_t kProtocolEof0 = 0x0D;
constexpr std::uint8_t kProtocolEof1 = 0x0A;
constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::uint8_t kVisionStateMessage = 0x01;
constexpr std::uint8_t kAimCommandMessage = 0x02;

std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> encode_vision_state(const VisionState& state);
std::vector<std::uint8_t> encode_aim_command(const AimCommand& command);

class PacketParser {
 public:
  std::optional<VisionState> push(std::uint8_t byte);
  void reset();

 private:
  std::vector<std::uint8_t> frame_;
  std::size_t expected_size_ = 0;
};

}  // namespace infantry_aim

