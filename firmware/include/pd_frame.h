#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

// 正点原子 PDxxS1 私有协议帧：C5 | addr | func | data | checksum | 5C
// 校验和 = (帧头 + 地址 + 功能码 + 数据) & 0xFF，不含帧尾。
// CAN 长帧由调用方切片，本文件不添加分片头。

namespace pd {

constexpr uint8_t kHead = 0xC5;
constexpr uint8_t kTail = 0x5C;
constexpr uint32_t kHostTxExtId = 0x1000;

enum Func : uint8_t {
  kCalEncoder = 0x01,
  kRestart = 0x02,
  kReadVersion = 0x20,
  kReadSpeed = 0x29,
  kReadPos = 0x2A,
  kReadMotorStatus = 0x2C,
  kSetSlaveAddr = 0x60,
  kSetCanId = 0x6C,
  kSpeedMode = 0xF1,
  kAbsPos = 0xF2,
  kRelPos = 0xF3,
  kAngleZero = 0xF8,
  kMotorEnable = 0xFA,
  kStopNow = 0xFC,
};

struct ParsedFrame {
  uint8_t addr = 0;
  uint8_t func = 0;
  std::vector<uint8_t> data;
  bool checksum_ok = false;
  std::vector<uint8_t> raw;
};

uint8_t checksum(const uint8_t* data, size_t length);

std::vector<uint8_t> build(uint8_t addr, uint8_t func, const uint8_t* payload, size_t payload_len);

std::vector<uint8_t> read_simple(uint8_t addr, uint8_t func);
std::vector<uint8_t> motor_enable(uint8_t addr, uint8_t en);
std::vector<uint8_t> stop_now(uint8_t addr);
std::vector<uint8_t> set_slave_addr(uint8_t addr, uint8_t new_addr);
std::vector<uint8_t> set_can_id(uint8_t addr, uint32_t id);
std::vector<uint8_t> speed_mode(uint8_t addr, uint8_t dir, uint8_t acc, float speed_rpm);

// 与 2025-12-22 官方例程 smd_pos_mode / smd_pos_rel_mode 的字节布局一致：
// 脉冲数之后有一个保持为 0 的字节，校验和覆盖该字节。手册正文没有逐字节印出它。
std::vector<uint8_t> position_mode(uint8_t func, uint8_t addr, uint8_t dir, uint8_t acc,
                                   uint16_t speed_rpm, uint32_t pulses);

bool parse_one(const uint8_t* bytes, size_t length, ParsedFrame& out);

std::vector<std::vector<uint8_t>> slice_can(const uint8_t* frame, size_t length, size_t chunk = 8);

class CanReassembler {
 public:
  explicit CanReassembler(uint32_t silence_ms = 5);

  void set_silence_ms(uint32_t silence_ms);
  void push(uint32_t now_ms, const uint8_t* data, size_t length);
  void clear();
  bool poll(uint32_t now_ms, std::vector<uint8_t>& out);

 private:
  uint32_t silence_ms_;
  uint32_t last_ms_ = 0;
  bool have_ = false;
  std::vector<uint8_t> buf_;
};

}  // namespace pd
