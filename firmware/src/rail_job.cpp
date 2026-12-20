#include "rail_job.h"

#include "json_mini.h"
#include "modbus_rtu.h"

#include <math.h>

#include <sstream>

namespace railjob {
namespace {

constexpr modbus::CrcOrder kCrc = modbus::kCrcLowFirst;
constexpr int kModeHome = 1;
constexpr int kModeMove = 2;
constexpr int kHomeLimits = 1;
constexpr int kHomeTime = 2;
constexpr int kHomeGo = 3;
constexpr int kHomePoll = 4;
constexpr int kHomeZero = 5;
constexpr int kHomeLeft = 6;
constexpr int kHomeRight = 7;
constexpr int kHomeArm = 8;
constexpr int kMoveArm = 9;
constexpr int kMoveRead = 10;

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

std::vector<uint8_t> relative_move(uint8_t station, uint8_t dir, uint8_t acc, uint16_t speed, uint32_t pulses) {
  const uint8_t data[8] = {
      dir,
      acc,
      static_cast<uint8_t>((speed >> 8) & 0xFF),
      static_cast<uint8_t>(speed & 0xFF),
      static_cast<uint8_t>((pulses >> 24) & 0xFF),
      static_cast<uint8_t>((pulses >> 16) & 0xFF),
      static_cast<uint8_t>((pulses >> 8) & 0xFF),
      static_cast<uint8_t>(pulses & 0xFF),
  };
  return modbus::write_multiple(station, 0x00F3, data, 8, kCrc);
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

bool reply_ok(const std::vector<uint8_t>& frame, uint8_t station, uint8_t function) {
  return frame.size() >= 5 && frame[0] == station && frame[1] == function &&
         modbus::crc_ok(frame.data(), frame.size(), kCrc);
}

bool status_byte(const std::vector<uint8_t>& frame, uint8_t station, uint8_t& status) {
  if (!reply_ok(frame, station, 0x04) || frame.size() != 7 || frame[2] != 2) {
    return false;
  }
  status = frame[4];
  return true;
}

bool raw_position(const std::vector<uint8_t>& frame, uint8_t station, int32_t& raw) {
  if (!reply_ok(frame, station, 0x04) || frame.size() != 9 || frame[2] != 4) {
    return false;
  }
  const uint32_t bits = (static_cast<uint32_t>(frame[3]) << 24) | (static_cast<uint32_t>(frame[4]) << 16) |
                        (static_cast<uint32_t>(frame[5]) << 8) | frame[6];
  raw = static_cast<int32_t>(bits);
  return true;
}

std::string homed_json(int gimbal, int station, int home_dir, bool ok, const char* msg) {
  std::ostringstream out;
  out << "{\"evt\":\"homed\",\"gimbal\":" << gimbal << ",\"station\":" << station << ",\"ok\":"
      << (ok ? "true" : "false");
  if (ok) {
    out << ",\"home_dir\":" << home_dir << ",\"away_dir\":" << (home_dir ^ 1) << ",\"pos_counts\":0";
  }
  if (msg != nullptr && msg[0] != '\0') {
    out << ",\"msg\":\"" << jsonmini::escape(msg) << "\"";
  }
  out << "}";
  return out.str();
}

}  // namespace

Machine& shared_machine() {
  static Machine machine;
  return machine;
}

int32_t homing_timeout_ms(uint16_t speed_rpm, double counts_per_mm) {
  const double rpm = speed_rpm < 1 ? 1.0 : static_cast<double>(speed_rpm);
  double mm_per_rev = 30.0;
  if (counts_per_mm > 0.0) {
    const double from_counts = 51200.0 / counts_per_mm;
    if (from_counts > 0.0) {
      mm_per_rev = from_counts;
    }
  }
  const double ms = (2500.0 / (rpm * mm_per_rev / 60.0)) * 1500.0;
  if (ms < 90000.0) {
    return 90000;
  }
  if (ms > 300000.0) {
    return 300000;
  }
  return static_cast<int32_t>(std::llround(ms));
}

void Machine::abort() {
  active_ = false;
  mode_ = 0;
  phase_ = 0;
  bad_replies_ = 0;
}

Output Machine::retry_phase(uint8_t station) {
  if (mode_ == kModeHome && phase_ == kHomeLimits) {
    return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kHomeLimits);
  }
  if (mode_ == kModeHome && phase_ == kHomeTime) {
    return send_frame(write_i32(station, 0x0095, homing_timeout_ms(speed_rpm_, counts_per_mm_)), kHomeTime);
  }
  if (mode_ == kModeHome && phase_ == kHomeGo) {
    return send_frame(home_left(station, home_dir_, speed_rpm_), kHomeGo);
  }
  if (mode_ == kModeHome && phase_ == kHomePoll) {
    return send_frame(modbus::read_input(station, 0x0096, 1, kCrc), kHomePoll);
  }
  if (mode_ == kModeHome && phase_ == kHomeZero) {
    return send_frame(modbus::write_single(station, 0x00F8, 0x0001, kCrc), kHomeZero);
  }
  if (mode_ == kModeHome && phase_ == kHomeLeft) {
    return send_frame(write_i32(station, 0x0090, 0), kHomeLeft);
  }
  if (mode_ == kModeHome && phase_ == kHomeRight) {
    const int away = home_dir_ ^ 1;
    long long span = std::llround(2000.0 * counts_per_mm_);
    if (away != 0) {
      span = -span;
    }
    return send_frame(write_i32(station, 0x0098, static_cast<int32_t>(span)), kHomeRight);
  }
  if (mode_ == kModeHome && phase_ == kHomeArm) {
    return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kHomeArm);
  }
  if (mode_ == kModeMove && phase_ == kMoveArm) {
    return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kMoveArm);
  }
  if (mode_ == kModeMove && phase_ == kMoveRead) {
    return send_frame(modbus::read_input(station, 0x002A, 2, kCrc), kMoveRead);
  }
  return fail("{\"evt\":\"err\",\"ok\":false,\"code\":\"rail_state\",\"msg\":\"导轨动作状态中断\"}");
}

Output Machine::fail(const std::string& message) {
  Output out;
  out.message = message;
  abort();
  return out;
}

Output Machine::send_frame(const std::vector<uint8_t>& frame, int phase) {
  Output out;
  out.send = true;
  out.frame = frame;
  phase_ = phase;
  if (frame.size() > 3 && frame[1] == 0x04 && frame[3] == 0x96) {
    out.hold_ms = 100;
  }
  return out;
}

Output Machine::start_home(int gimbal, uint8_t station, uint8_t home_dir, uint16_t speed_rpm, double counts_per_mm) {
  abort();
  active_ = true;
  mode_ = kModeHome;
  gimbal_ = gimbal;
  station_ = station;
  home_dir_ = home_dir;
  speed_rpm_ = speed_rpm;
  counts_per_mm_ = counts_per_mm > 0 ? counts_per_mm : (51200.0 / 30.0);
  return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kHomeLimits);
}

Output Machine::start_move(int gimbal, uint8_t station, uint8_t acc, uint16_t speed_rpm, double mm,
                           double counts_per_mm) {
  abort();
  active_ = true;
  mode_ = kModeMove;
  gimbal_ = gimbal;
  station_ = station;
  acc_ = acc;
  speed_rpm_ = speed_rpm;
  mm_ = mm;
  counts_per_mm_ = counts_per_mm;
  return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kMoveArm);
}

Output Machine::on_timeout() {
  if (!active_) {
    return Output();
  }
  const int gimbal = gimbal_;
  const int station = station_;
  const bool homing = mode_ == kModeHome;
  abort();
  Output out;
  if (homing) {
    out.message = homed_json(gimbal, station, 0, false, "回零没有等到应答，位置未清零");
  } else {
    std::ostringstream text;
    text << "{\"evt\":\"rail_move\",\"ok\":false,\"gimbal\":" << gimbal << ",\"station\":" << station
         << ",\"msg\":\"没有读到当前位置，没有移动\"}";
    out.message = text.str();
  }
  return out;
}

Output Machine::on_reply(hostcmd::Runtime& runtime, const std::vector<uint8_t>& frame) {
  if (!active_) {
    return Output();
  }
  const uint8_t station = station_;
  const uint8_t expect_fc = (phase_ == kHomePoll || phase_ == kMoveRead) ? 0x04
                            : (phase_ == kHomeTime || phase_ == kHomeGo || phase_ == kHomeLeft || phase_ == kHomeRight)
                                  ? 0x10
                                  : 0x06;
  if (!reply_ok(frame, station, expect_fc)) {
    if (bad_replies_ < 3) {
      ++bad_replies_;
      return retry_phase(station);
    }
    if (mode_ == kModeHome) {
      return fail(homed_json(gimbal_, station, home_dir_, false, "回零应答校验失败，位置未清零"));
    }
    return fail(std::string("{\"evt\":\"rail_move\",\"ok\":false,\"gimbal\":") + std::to_string(gimbal_) +
                ",\"station\":" + std::to_string(station) + ",\"msg\":\"当前位置应答校验失败，没有移动\"}");
  }
  bad_replies_ = 0;
  if (mode_ == kModeHome && phase_ == kHomeLimits) {
    return send_frame(write_i32(station, 0x0095, homing_timeout_ms(speed_rpm_, counts_per_mm_)), kHomeTime);
  }
  if (mode_ == kModeHome && phase_ == kHomeTime) {
    return send_frame(home_left(station, home_dir_, speed_rpm_), kHomeGo);
  }
  if (mode_ == kModeHome && phase_ == kHomeGo) {
    return send_frame(modbus::read_input(station, 0x0096, 1, kCrc), kHomePoll);
  }
  if (mode_ == kModeHome && phase_ == kHomePoll) {
    uint8_t status = 0xFF;
    if (!status_byte(frame, station, status) || status == 0 || status == 1 || (status != 2 && status != 3)) {
      return send_frame(modbus::read_input(station, 0x0096, 1, kCrc), kHomePoll);
    }
    if (status == 3) {
      return fail(homed_json(gimbal_, station, home_dir_, false, "回零状态 0x96 为 3，没有找到左限位，位置未清零"));
    }
    return send_frame(modbus::write_single(station, 0x00F8, 0x0001, kCrc), kHomeZero);
  }
  if (mode_ == kModeHome && phase_ == kHomeZero) {
    return send_frame(write_i32(station, 0x0090, 0), kHomeLeft);
  }
  if (mode_ == kModeHome && phase_ == kHomeLeft) {
    const int away = home_dir_ ^ 1;
    long long span = std::llround(2000.0 * counts_per_mm_);
    if (away != 0) {
      span = -span;
    }
    return send_frame(write_i32(station, 0x0098, static_cast<int32_t>(span)), kHomeRight);
  }
  if (mode_ == kModeHome && phase_ == kHomeRight) {
    return send_frame(modbus::write_single(station, 0x0099, 0x0001, kCrc), kHomeArm);
  }
  if (mode_ == kModeHome && phase_ == kHomeArm) {
    if (gimbal_ >= 1 && gimbal_ <= 4) {
      runtime.homed[gimbal_ - 1] = true;
      runtime.home_dir[gimbal_ - 1] = home_dir_;
    }
    return fail(homed_json(gimbal_, station, home_dir_, true, nullptr));
  }
  if (mode_ == kModeMove && phase_ == kMoveArm) {
    return send_frame(modbus::read_input(station, 0x002A, 2, kCrc), kMoveRead);
  }
  if (mode_ == kModeMove && phase_ == kMoveRead) {
    int32_t raw = 0;
    if (!raw_position(frame, station, raw)) {
      return fail(std::string("{\"evt\":\"rail_move\",\"ok\":false,\"gimbal\":") + std::to_string(gimbal_) +
                  ",\"station\":" + std::to_string(station) + ",\"msg\":\"当前位置应答无法解析，没有移动\"}");
    }
    if (gimbal_ < 1 || gimbal_ > 4 || !runtime.homed[gimbal_ - 1]) {
      return fail(std::string("{\"evt\":\"rail_move\",\"ok\":false,\"gimbal\":") + std::to_string(gimbal_) +
                  ",\"msg\":\"请先做左有限位回零，当前位置还没有清零\"}");
    }
    const int home_dir = runtime.home_dir[gimbal_ - 1] & 1;
    const int away_dir = home_dir ^ 1;
    const int64_t current = away_dir == 0 ? static_cast<int64_t>(raw) : -static_cast<int64_t>(raw);
    const long long target = std::llround(mm_ * counts_per_mm_);
    const long long delta = target - current;
    std::ostringstream out;
    out << "{\"evt\":\"rail_move\",\"ok\":true,\"gimbal\":" << gimbal_ << ",\"station\":" << static_cast<int>(station)
        << ",\"current_counts\":" << current << ",\"target_counts\":" << target << ",\"delta_counts\":" << delta;
    if (delta == 0) {
      out << ",\"direction\":\"stay\"}";
      return fail(out.str());
    }
    if (delta > 4294967295LL || delta < -4294967295LL) {
      return fail(std::string("{\"evt\":\"rail_move\",\"ok\":false,\"gimbal\":") + std::to_string(gimbal_) +
                  ",\"msg\":\"位移计数超出一帧能写的范围，没有移动\"}");
    }
    const bool away = delta > 0;
    const uint8_t dir = static_cast<uint8_t>(away ? away_dir : home_dir);
    const uint32_t pulses = static_cast<uint32_t>(away ? delta : -delta);
    const std::vector<uint8_t> move = relative_move(station, dir, acc_, speed_rpm_, pulses);
    out << ",\"direction\":\"" << (away ? "away" : "toward") << "\",\"adu\":\""
        << jsonmini::hex_of(move.data(), move.size()) << "\"}";
    Output step;
    step.send = true;
    step.frame = move;
    step.message = out.str();
    abort();
    return step;
  }
  return fail("{\"evt\":\"err\",\"ok\":false,\"code\":\"rail_state\",\"msg\":\"导轨动作状态中断\"}");
}

}  // namespace railjob
