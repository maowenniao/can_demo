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
  bool zero_set = false;
  bool lock_reg_set = false;
  uint16_t lock_reg = 0;
  bool fault_reset_reg_set = false;
  uint16_t fault_reset_reg = 0;
};

struct Runtime {
  bool armed = false;
  GimbalSetup gimbal[4];
  Runtime();
};

struct Result {
  std::string json;
  std::vector<Action> actions;
  bool clear_queue = false;
  bool abort_calib = false;
  bool start_calib = false;
  int calib_gimbal = 0;
  uint8_t calib_dir = 0;
  uint16_t calib_speed = 0;
};

Result handle_line(Runtime& runtime, const std::string& line);

}  // namespace hostcmd
