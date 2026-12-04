#pragma once

#include <stdint.h>

#include <string>
#include <vector>

namespace hostcmd {

enum ActionType {
  kNone = 0,
  kCan = 1,
  kModbusWrite = 2,
  kModbusRead = 3,
};

struct Action {
  ActionType type = kNone;
  int gimbal = 0;
  std::vector<uint8_t> bytes;
  uint8_t station = 0;
  uint16_t reg = 0;
  uint16_t value = 0;
};

struct GimbalSetup {
  uint8_t stepper_addr = 1;
  int servo_station = -1;
  bool target_reg_set = false;
  uint16_t target_reg = 0;
  bool torque_reg_set = false;
  uint16_t torque_reg = 0;
  bool zero_counts_set = false;
  double zero_counts = 0;
  bool counts_per_rev_set = false;
  double counts_per_rev = 0;
  bool clockwise_positive = true;
};

struct Runtime {
  bool armed = false;
  int crc_order = 0;
  GimbalSetup gimbal[4];
  Runtime();
};

struct Result {
  std::string json;
  std::vector<Action> actions;
};

Result handle_line(Runtime& runtime, const std::string& line);

}  // namespace hostcmd
