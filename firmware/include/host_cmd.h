#pragma once

#include <stdint.h>

#include <string>
#include <vector>

namespace hostcmd {

enum ActionType {
  kNone = 0,
  kModbus = 1,
};

struct Action {
  ActionType type = kNone;
  int gimbal = 0;
  uint8_t station = 0;
  std::vector<uint8_t> bytes;
};

struct GimbalSetup {
  uint8_t stepper_station = 1;
  int servo_station = 11;
  bool target_reg_set = false;
  uint16_t target_reg = 0;
  bool torque_reg_set = false;
  uint16_t torque_reg = 0;
  bool zero_counts_set = false;
  double zero_counts = 0;
  bool counts_per_rev_set = false;
  double counts_per_rev = 0;
  bool counts_per_mm_set = false;
  double counts_per_mm = 0;
  bool clockwise_positive = true;
};

struct Runtime {
  bool armed = false;
  GimbalSetup gimbal[4];
  Runtime();
};

struct Result {
  std::string json;
  std::vector<Action> actions;
};

Result handle_line(Runtime& runtime, const std::string& line);

}  // namespace hostcmd
