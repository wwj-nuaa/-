#include <cassert>
#include <cstdint>
#include <vector>

#include "infantry_aim/protocol.hpp"

int main() {
  infantry_aim::VisionState sent;
  sent.mode = infantry_aim::Mode::kAutoAim;
  sent.bullet_speed_mps = 27.5F;
  sent.gimbal_quaternion = {0.5F, 0.1F, -0.2F, 0.3F};
  sent.controller_time_us = 12345678U;
  sent.data_valid = true;
  std::vector<std::uint8_t> packet = infantry_aim::encode_vision_state(sent);
  assert(packet.size() == 35U);

  infantry_aim::PacketParser parser;
  assert(!parser.push(0xCC));
  for (std::size_t i = 0; i + 1 < packet.size(); ++i) assert(!parser.push(packet[i]));
  const auto received = parser.push(packet.back());
  assert(received);
  assert(received->mode == infantry_aim::Mode::kAutoAim);
  assert(received->bullet_speed_mps == 27.5F);
  assert(received->gimbal_quaternion.z == 0.3F);
  assert(received->controller_time_us == 12345678U);
  assert(received->data_valid);

  packet[8] ^= 0x01U;
  for (std::uint8_t byte : packet) assert(!parser.push(byte));

  packet = infantry_aim::encode_vision_state(sent);
  packet.back() = 0x00U;
  for (std::uint8_t byte : packet) assert(!parser.push(byte));

  sent.data_valid = false;
  packet = infantry_aim::encode_vision_state(sent);
  for (std::size_t i = 0; i + 1 < packet.size(); ++i) assert(!parser.push(packet[i]));
  const auto invalid = parser.push(packet.back());
  assert(invalid && !invalid->data_valid);
}

