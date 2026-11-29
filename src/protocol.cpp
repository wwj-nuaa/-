#include "infantry_aim/protocol.hpp"

#include <array>
#include <cstring>

namespace infantry_aim {
namespace {

constexpr std::size_t kHeaderSize = 5;
constexpr std::size_t kCrcSize = 2;
constexpr std::size_t kTailSize = 2;
constexpr std::size_t kVisionPayloadSize = 26;
constexpr std::size_t kAimPayloadSize = 17;

void append_u16(std::vector<std::uint8_t>& output, std::uint16_t value) {
  output.push_back(static_cast<std::uint8_t>(value & 0xFFU));
  output.push_back(static_cast<std::uint8_t>(value >> 8U));
}

void append_u32(std::vector<std::uint8_t>& output, std::uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8) output.push_back(static_cast<std::uint8_t>(value >> shift));
}

void append_float(std::vector<std::uint8_t>& output, float value) {
  static_assert(sizeof(float) == sizeof(std::uint32_t), "float must be 32 bit");
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  append_u32(output, bits);
}

std::uint32_t read_u32(const std::uint8_t* input) {
  return static_cast<std::uint32_t>(input[0]) |
         (static_cast<std::uint32_t>(input[1]) << 8U) |
         (static_cast<std::uint32_t>(input[2]) << 16U) |
         (static_cast<std::uint32_t>(input[3]) << 24U);
}

float read_float(const std::uint8_t* input) {
  const std::uint32_t bits = read_u32(input);
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

std::vector<std::uint8_t> frame(std::uint8_t type, const std::vector<std::uint8_t>& payload) {
  std::vector<std::uint8_t> output;
  output.reserve(kHeaderSize + payload.size() + kCrcSize + kTailSize);
  output.push_back(kProtocolSof0);
  output.push_back(kProtocolSof1);
  output.push_back(kProtocolVersion);
  output.push_back(type);
  output.push_back(static_cast<std::uint8_t>(payload.size()));
  for (const std::uint8_t byte : payload) output.push_back(byte);
  append_u16(output, crc16_ccitt(output.data(), output.size()));
  output.push_back(kProtocolEof0);
  output.push_back(kProtocolEof1);
  return output;
}

}  // namespace

std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t size) {
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i]) << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ? static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U)
                             : static_cast<std::uint16_t>(crc << 1U);
    }
  }
  return crc;
}

std::vector<std::uint8_t> encode_vision_state(const VisionState& state) {
  std::vector<std::uint8_t> payload;
  payload.reserve(kVisionPayloadSize);
  payload.push_back(static_cast<std::uint8_t>(state.mode));
  append_float(payload, state.bullet_speed_mps);
  append_float(payload, state.gimbal_quaternion.w);
  append_float(payload, state.gimbal_quaternion.x);
  append_float(payload, state.gimbal_quaternion.y);
  append_float(payload, state.gimbal_quaternion.z);
  append_u32(payload, state.controller_time_us);
  payload.push_back(state.data_valid ? 0x01U : 0x00U);
  return frame(kVisionStateMessage, payload);
}

std::vector<std::uint8_t> encode_aim_command(const AimCommand& command) {
  std::vector<std::uint8_t> payload;
  payload.reserve(kAimPayloadSize);
  append_float(payload, command.yaw_relative_rad);
  append_float(payload, command.pitch_relative_rad);
  append_float(payload, command.yaw_velocity_rad_s);
  append_float(payload, command.pitch_velocity_rad_s);
  payload.push_back(command.target_valid ? 1U : 0U);
  return frame(kAimCommandMessage, payload);
}

void PacketParser::reset() {
  frame_.clear();
  expected_size_ = 0;
}

std::optional<VisionState> PacketParser::push(std::uint8_t byte) {
  if (frame_.empty()) {
    if (byte == kProtocolSof0) frame_.push_back(byte);
    return std::nullopt;
  }
  if (frame_.size() == 1) {
    if (byte == kProtocolSof1) frame_.push_back(byte);
    else if (byte != kProtocolSof0) reset();
    return std::nullopt;
  }
  frame_.push_back(byte);
  if (frame_.size() == kHeaderSize) {
    const std::size_t payload_size = frame_[4];
    expected_size_ = kHeaderSize + payload_size + kCrcSize + kTailSize;
    if (payload_size > 64 || expected_size_ < kHeaderSize + kCrcSize + kTailSize) reset();
    return std::nullopt;
  }
  if (!expected_size_ || frame_.size() < expected_size_) return std::nullopt;
  if (frame_.size() > expected_size_) {
    reset();
    return std::nullopt;
  }

  const std::size_t crc_offset = expected_size_ - kTailSize - kCrcSize;
  const std::uint16_t received = static_cast<std::uint16_t>(frame_[crc_offset]) |
                                 (static_cast<std::uint16_t>(frame_[crc_offset + 1]) << 8U);
  const bool valid = frame_[expected_size_ - 2] == kProtocolEof0 &&
                     frame_[expected_size_ - 1] == kProtocolEof1 &&
                     crc16_ccitt(frame_.data(), crc_offset) == received;
  if (!valid || frame_[2] != kProtocolVersion || frame_[3] != kVisionStateMessage ||
      frame_[4] != kVisionPayloadSize) {
    reset();
    return std::nullopt;
  }
  const std::uint8_t* p = frame_.data() + kHeaderSize;
  VisionState state;
  state.mode = p[0] == static_cast<std::uint8_t>(Mode::kAutoAim) ? Mode::kAutoAim : Mode::kIdle;
  state.bullet_speed_mps = read_float(p + 1);
  state.gimbal_quaternion = {read_float(p + 5), read_float(p + 9), read_float(p + 13), read_float(p + 17)};
  state.controller_time_us = read_u32(p + 21);
  state.data_valid = p[25] == 0x01U;
  reset();
  return state;
}

}  // namespace infantry_aim

