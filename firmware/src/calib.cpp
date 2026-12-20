#include "calib.h"

#include <math.h>

#include "modbus_rtu.h"
#include "rail_job.h"

namespace calib {
namespace {

constexpr modbus::CrcOrder kCrc = modbus::kCrcLowFirst;
constexpr int kEnable = 1;
constexpr int kLimits = 2;
constexpr int kHomeTime = 9;
constexpr int kHome = 3;
constexpr int kReadHome = 4;
constexpr int kReadStall = 5;
constexpr int kReadRun = 6;
constexpr int kBackoff = 7;
constexpr int kZero = 8;
constexpr int kOriginLeft = 10;
constexpr int kOriginRight = 11;
constexpr int kOriginEnable = 12;

// 每次退让 1 个计数，不是毫米。200 次是主站放弃上限，不是手册行程。
constexpr int kBackoffGiveUp = 200;

std::vector<uint8_t> home_left(uint8_t station, uint8_t dir, uint16_t speed) {
  const uint32_t rpm = speed;
  const uint8_t data[8] = {
      2,
      dir,
      static_cast<uint8_t>((rpm >> 24) & 0xFF),
      static_cast<uint8_t>((rpm >> 16) & 0xFF),
      static_cast<uint8_t>((rpm >> 8) & 0xFF),
      static_cast<uint8_t>(rpm & 0xFF),
      0,
      0,
  };
  return modbus::write_multiple(station, 0x0091, data, 8, kCrc);
}

std::vector<uint8_t> write_i32(uint8_t station, uint16_t reg, int32_t value) {
  const uint32_t bits = static_cast<uint32_t>(value);
  const uint8_t data[4] = {
      static_cast<uint8_t>((bits >> 24) & 0xFF),
      static_cast<uint8_t>((bits >> 16) & 0xFF),
      static_cast<uint8_t>((bits >> 8) & 0xFF),
      static_cast<uint8_t>(bits & 0xFF),
  };
  return modbus::write_multiple(station, reg, data, 4, kCrc);
}

std::vector<uint8_t> backoff(uint8_t station, uint8_t away_dir, uint16_t speed) {
  const uint8_t data[8] = {
      away_dir,
      1,
      static_cast<uint8_t>((speed >> 8) & 0xFF),
      static_cast<uint8_t>(speed & 0xFF),
      0,
      0,
      0,
      1,
  };
  return modbus::write_multiple(station, 0x00F3, data, 8, kCrc);
}

}  // namespace

Machine& shared_machine() {
  static Machine machine;
  return machine;
}

void Machine::abort() {
  active_ = false;
  phase_ = 0;
  backoff_steps_ = 0;
  bad_replies_ = 0;
  last_frame_.clear();
}

Output Machine::finish(const std::string& message) {
  Output out;
  out.finished = true;
  out.message = message;
  abort();
  return out;
}

Output Machine::send_frame(uint8_t station, const std::vector<uint8_t>& frame, int phase) {
  Output out;
  out.send = true;
  out.station = station;
  out.frame = frame;
  last_frame_ = frame;
  phase_ = phase;
  return out;
}

bool Machine::read_status_byte(const std::vector<uint8_t>& frame, uint8_t& status) const {
  if (frame.size() != 7 || frame[0] != input_.stepper || frame[1] != 0x04 || frame[2] != 2 ||
      !modbus::crc_ok(frame.data(), frame.size(), kCrc)) {
    return false;
  }
  status = frame[4];
  return true;
}

bool calib_reply_ok(const std::vector<uint8_t>& frame, uint8_t station, uint8_t function) {
  return frame.size() >= 5 && frame[0] == station && frame[1] == function &&
         modbus::crc_ok(frame.data(), frame.size(), kCrc);
}

Output Machine::start(const Input& input) {
  abort();
  if (input.gimbal < 1 || input.gimbal > 4 || input.stepper < 1 || input.servo < 1) {
    return finish("校准站号无效");
  }
  input_ = input;
  active_ = true;
  backoff_steps_ = 0;
  return send_frame(input.stepper, modbus::write_single(input.stepper, 0x00FA, 0x0000, kCrc), kEnable);
}

Output Machine::on_timeout() {
  if (!active_) {
    return Output();
  }
  const int gimbal = input_.gimbal;
  Output out = finish("这一台校准没有等到应答");
  out.message = std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(gimbal) +
                ",\"ok\":false,\"msg\":\"这一台校准没有等到应答\"}";
  return out;
}

Output Machine::on_reply(const std::vector<uint8_t>& frame) {
  if (!active_) {
    return Output();
  }
  const uint8_t stepper = input_.stepper;
  const uint8_t expect_station = phase_ == 0 ? input_.servo : stepper;
  uint8_t expect_fc = 0x06;
  if (phase_ == kReadHome || phase_ == kReadStall || phase_ == kReadRun) {
    expect_fc = 0x04;
  } else if (phase_ == kHomeTime || phase_ == kHome || phase_ == kBackoff || phase_ == kOriginLeft ||
             phase_ == kOriginRight) {
    expect_fc = 0x10;
  }
  if (!calib_reply_ok(frame, expect_station, expect_fc)) {
    if (bad_replies_ < 3) {
      ++bad_replies_;
      Output retry;
      retry.send = true;
      retry.station = expect_station;
      retry.frame = last_frame_;
      retry.hold_ms = (phase_ == kReadHome) ? 100 : 0;
      return retry;
    }
    return finish("{\"evt\":\"calib\",\"ok\":false,\"msg\":\"校准应答校验失败\"}");
  }
  bad_replies_ = 0;
  if (phase_ == kEnable) {
    return send_frame(stepper, modbus::write_single(stepper, 0x0099, 0x0001, kCrc), kLimits);
  }
  if (phase_ == kLimits) {
    const double per_mm = input_.counts_per_mm > 0 ? input_.counts_per_mm : (51200.0 / 30.0);
    return send_frame(stepper, write_i32(stepper, 0x0095, railjob::homing_timeout_ms(input_.speed_rpm, per_mm)),
                      kHomeTime);
  }
  if (phase_ == kHomeTime) {
    return send_frame(stepper, home_left(stepper, input_.dir, input_.speed_rpm), kHome);
  }
  if (phase_ == kHome) {
    Output out = send_frame(stepper, modbus::read_input(stepper, 0x0096, 1, kCrc), kReadHome);
    out.hold_ms = 100;
    return out;
  }
  if (phase_ == kReadHome) {
    uint8_t status = 0xFF;
    if (!read_status_byte(frame, status) || status == 0 || status == 1) {
      Output out = send_frame(stepper, modbus::read_input(stepper, 0x0096, 1, kCrc), kReadHome);
      out.hold_ms = 100;
      return out;
    }
    if (status == 3) {
      return finish(std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(input_.gimbal) +
                    ",\"ok\":false,\"msg\":\"回零状态 0x96 为 3，未找到零点。手册没有单独的限位输入寄存器\"}");
    }
    if (status != 2) {
      Output out = send_frame(stepper, modbus::read_input(stepper, 0x0096, 1, kCrc), kReadHome);
      out.hold_ms = 100;
      return out;
    }
    return send_frame(stepper, modbus::read_input(stepper, 0x002D, 1, kCrc), kReadStall);
  }
  if (phase_ == kReadStall) {
    uint8_t status = 0;
    if (!read_status_byte(frame, status)) {
      return send_frame(stepper, modbus::read_input(stepper, 0x002D, 1, kCrc), kReadStall);
    }
    if (status == 1) {
      if (backoff_steps_ >= kBackoffGiveUp) {
        return finish(std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(input_.gimbal) +
                      ",\"ok\":false,\"msg\":\"堵转标志 0x2D 仍为 1。退让已达主站上限，没有改 counts_per_mm\"}");
      }
      ++backoff_steps_;
      return send_frame(stepper, backoff(stepper, static_cast<uint8_t>(input_.dir ^ 1), input_.speed_rpm),
                        kBackoff);
    }
    return send_frame(stepper, modbus::read_input(stepper, 0x002C, 1, kCrc), kReadRun);
  }
  if (phase_ == kBackoff) {
    return send_frame(stepper, modbus::read_input(stepper, 0x002D, 1, kCrc), kReadStall);
  }
  if (phase_ == kReadRun) {
    uint8_t status = 0;
    if (read_status_byte(frame, status) && status == 4) {
      if (backoff_steps_ >= kBackoffGiveUp) {
        return finish(std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(input_.gimbal) +
                      ",\"ok\":false,\"msg\":\"运行状态 0x2C 仍为堵转。退让已达主站上限\"}");
      }
      ++backoff_steps_;
      return send_frame(stepper, backoff(stepper, static_cast<uint8_t>(input_.dir ^ 1), input_.speed_rpm),
                        kBackoff);
    }
    return send_frame(stepper, modbus::write_single(stepper, 0x00F8, 0x0001, kCrc), kZero);
  }
  if (phase_ == kZero) {
    return send_frame(stepper, write_i32(stepper, 0x0090, 0), kOriginLeft);
  }
  if (phase_ == kOriginLeft) {
    const double per_mm = input_.counts_per_mm > 0 ? input_.counts_per_mm : (51200.0 / 30.0);
    long long span = ::llround(2000.0 * per_mm);
    if ((input_.dir ^ 1) != 0) {
      span = -span;
    }
    return send_frame(stepper, write_i32(stepper, 0x0098, static_cast<int32_t>(span)), kOriginRight);
  }
  if (phase_ == kOriginRight) {
    return send_frame(stepper, modbus::write_single(stepper, 0x0099, 0x0001, kCrc), kOriginEnable);
  }
  if (phase_ == kOriginEnable) {
    Output out;
    out.mark_homed = true;
    out.home_dir = input_.dir;
    out.homed_gimbal = input_.gimbal;
    out.homed_station = stepper;
    if (!input_.servo_zero_set || !input_.target_reg_set || input_.servo < 1) {
      out.finished = true;
      out.message = std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(input_.gimbal) +
                    ",\"ok\":true,\"servo_moved\":false,\"msg\":\"步进校准结束。请先设置零位，舵机未回零\"}";
      abort();
      return out;
    }
    auto center = modbus::write_single(input_.servo, input_.target_reg, 2048, kCrc);
    out = send_frame(input_.servo, center, 0);
    out.finished = true;
    out.mark_homed = true;
    out.home_dir = input_.dir;
    out.homed_gimbal = input_.gimbal;
    out.homed_station = stepper;
    out.message = std::string("{\"evt\":\"calib\",\"gimbal\":") + std::to_string(input_.gimbal) +
                  ",\"ok\":true,\"servo_moved\":true,\"station\":" + std::to_string(input_.servo) +
                  ",\"msg\":\"同台舵机回到工作参考表所述中位 2048。尚未在 C002 核实\"}";
    active_ = false;
    return out;
  }
  return finish("{\"evt\":\"calib\",\"ok\":false,\"msg\":\"校准状态中断\"}");
}

}  // namespace calib
