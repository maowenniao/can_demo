#pragma once

#include <stdint.h>

#include <string>
#include <vector>

namespace calib {

struct Input {
  int gimbal = 0;
  uint8_t stepper = 0;
  uint8_t servo = 0;
  uint8_t dir = 0;
  uint16_t speed_rpm = 0;
  double counts_per_mm = 0;
  bool servo_zero_set = false;
  bool target_reg_set = false;
  uint16_t target_reg = 0;
};

struct Output {
  bool send = false;
  uint8_t station = 0;
  std::vector<uint8_t> frame;
  bool finished = false;
  std::string message;
  bool mark_homed = false;
  uint8_t home_dir = 0;
  int homed_gimbal = 0;
  uint8_t homed_station = 0;
  uint32_t hold_ms = 0;
};

class Machine {
 public:
  bool active() const { return active_; }
  int gimbal() const { return input_.gimbal; }

  void abort();
  Output start(const Input& input);
  Output on_reply(const std::vector<uint8_t>& frame);
  Output on_timeout();

 private:
  Output finish(const std::string& message);
  Output send_frame(uint8_t station, const std::vector<uint8_t>& frame, int phase);
  bool read_status_byte(const std::vector<uint8_t>& frame, uint8_t& status) const;

  bool active_ = false;
  Input input_{};
  int phase_ = 0;
  int backoff_steps_ = 0;
  int bad_replies_ = 0;
  std::vector<uint8_t> last_frame_;
};

Machine& shared_machine();

}  // namespace calib
