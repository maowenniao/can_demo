#pragma once

#include "host_cmd.h"

#include <string>
#include <vector>

// 总线在线扫描。只发已有文档依据的只读帧：
// 步进功能码 0x04，寄存器 0x2F（使能状态，和 read_enable 相同，见 docs/calibration.md）。
// 舵机功能码 0x03，寄存器是该台已配置的 position_reg。未配置则不发，避免编造地址。
// 不使用广播地址 0，不发写指令。

namespace busscan {

constexpr uint16_t kStepperProbeReg = 0x002F;
constexpr int kProbeAttempts = 2;

class Scanner {
 public:
  void start(hostcmd::Runtime& runtime);
  void abort(hostcmd::Runtime& runtime);
  bool active() const { return active_; }
  bool waiting() const { return waiting_; }
  bool next_frame(std::vector<uint8_t>& frame);
  void on_reply(hostcmd::Runtime& runtime, const std::vector<uint8_t>& frame);
  void on_timeout(hostcmd::Runtime& runtime);
  bool take_event(std::string& json);

 private:
  struct Job {
    uint8_t station = 0;
    int index = 0;
    bool servo = false;
    uint8_t function = 0;
    uint16_t reg = 0;
  };

  void advance(hostcmd::Runtime& runtime);
  void finish(hostcmd::Runtime& runtime);
  void publish(const hostcmd::Runtime& runtime);

  std::vector<Job> jobs_;
  size_t index_ = 0;
  int attempts_left_ = 0;
  bool active_ = false;
  bool waiting_ = false;
  bool event_ready_ = false;
  std::string event_;
};

std::string devices_json(const hostcmd::Runtime& runtime);
bool note_station(hostcmd::Runtime& runtime, uint8_t station, bool up);
bool note_reply(hostcmd::Runtime& runtime, uint8_t station, const std::vector<uint8_t>& frame);
bool blocked(const hostcmd::Runtime& runtime, int index, bool servo, std::string& code, std::string& message);

}  // namespace busscan
