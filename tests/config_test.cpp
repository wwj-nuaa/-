#include <cassert>

#include "infantry_aim/config.hpp"

int main() {
  const infantry_aim::AppConfig config = infantry_aim::load_config("configs/infantry.yaml");
  assert(config.serial.baud_rate == 115200);
  assert(config.detector.enemy_color == infantry_aim::ArmorColor::kRed);
  assert(config.controller.intrinsics.fx > 0.0);
}

