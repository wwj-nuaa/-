#include <cassert>

#include "infantry_aim/protocol.hpp"

int main() {
  infantry_aim::AimCommand command;
  command.yaw_relative_rad = 0.2F;
  command.pitch_relative_rad = -0.1F;
  command.yaw_velocity_rad_s = 1.0F;
  command.pitch_velocity_rad_s = -2.0F;
  command.target_valid = true;
  const auto packet = infantry_aim::encode_aim_command(command);
  assert(packet.size() == 26U);
  assert(packet[0] == infantry_aim::kProtocolSof0);
  assert(packet[1] == infantry_aim::kProtocolSof1);
  assert(packet[3] == infantry_aim::kAimCommandMessage);
  assert(packet[4] == 17U);
  assert(packet[packet.size() - 2] == infantry_aim::kProtocolEof0);
  assert(packet.back() == infantry_aim::kProtocolEof1);
  assert(infantry_aim::crc16_ccitt(packet.data(), packet.size() - 4) ==
         static_cast<std::uint16_t>(packet[packet.size() - 4] |
                                    (static_cast<std::uint16_t>(packet[packet.size() - 3]) << 8U)));
}

