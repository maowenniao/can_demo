#pragma once

#include <stdint.h>

#include <string>
#include <vector>

#include "host_cmd.h"

namespace railjob {

struct Output {
  bool send = false;
  std::vector<uint8_t> frame;
  std::string message;
};

class Machine {
 public:
  bool active() const { return active_; }
  int gimbal() const { return gimbal_; }

  void abort();
  Output start_home(int gimbal, uint8_t station, uint8_t home_dir, uint16_t speed_rpm);
  Output start_move(int gimbal, uint8_t station, uint8_t acc, uint16_t speed_rpm, double mm,
                    double counts_per_mm);
  Output on_reply(hostcmd::Runtime& runtime, const std::vector<uint8_t>& frame);
  Output on_timeout();

 private:
  Output fail(const std::string& message);
  Output send_frame(const std::vector<uint8_t>& frame, int phase);

  bool active_ = false;
  int mode_ = 0;
  int phase_ = 0;
  int gimbal_ = 0;
  uint8_t station_ = 0;
  uint8_t home_dir_ = 0;
  uint8_t acc_ = 0;
  uint16_t speed_rpm_ = 0;
  double mm_ = 0;
  double counts_per_mm_ = 0;
};

Machine& shared_machine();

}  // namespace railjob
