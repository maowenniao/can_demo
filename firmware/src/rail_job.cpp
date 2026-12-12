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
constexpr int kHomeGo = 2;
constexpr int kHomePoll = 3;
constexpr int kHomeZero = 4;
constexpr int kMoveRead = 5;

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

bool status_byte(const std::vector<uint8_t>& frame, uint8_t& status) {
  if (frame.size() < 5 || frame[1] != 0x04 || frame[2] < 2) {
    return false;
  }
  status = frame[4];
  return true;
}

bool raw_position(const std::vector<uint8_t>& frame, int32_t& raw) {
  if (frame.size() < 7 || frame[1] != 0x04 || frame[2] < 4) {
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

void Machine::abort() {
  active_ = false;
  mode_ = 0;
  phase_ = 0;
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
  return out;
}

Output Machine::start_home(int gimbal, uint8_t station, uint8_t home_dir, uint16_t speed_rpm) {
  abort();
  active_ = true;
  mode_ = kModeHome;
  gimbal_ = gimbal;
  station_ = station;
  home_dir_ = home_dir;
  speed_rpm_ = speed_rpm;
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
  return send_frame(modbus::read_input(station, 0x002A, 2, kCrc), kMoveRead);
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
  if (mode_ == kModeHome && phase_ == kHomeLimits) {
    return send_frame(home_left(station, home_dir_, speed_rpm_), kHomeGo);
  }
  if (mode_ == kModeHome && phase_ == kHomeGo) {
    return send_frame(modbus::read_input(station, 0x0096, 1, kCrc), kHomePoll);
  }
  if (mode_ == kModeHome && phase_ == kHomePoll) {
    uint8_t status = 0xFF;
    if (!status_byte(frame, status) || status == 0 || status == 1 || (status != 2 && status != 3)) {
      return send_frame(modbus::read_input(station, 0x0096, 1, kCrc), kHomePoll);
    }
    if (status == 3) {
      return fail(homed_json(gimbal_, station, home_dir_, false, "回零状态 0x96 为 3，没有找到左限位，位置未清零"));
    }
    return send_frame(modbus::write_single(station, 0x00F8, 0x0001, kCrc), kHomeZero);
  }
  if (mode_ == kModeHome && phase_ == kHomeZero) {
    if (gimbal_ >= 1 && gimbal_ <= 4) {
      runtime.homed[gimbal_ - 1] = true;
      runtime.home_dir[gimbal_ - 1] = home_dir_;
    }
    Output out = fail(homed_json(gimbal_, station, home_dir_, true, nullptr));
    return out;
  }
  if (mode_ == kModeMove && phase_ == kMoveRead) {
    int32_t raw = 0;
    if (!raw_position(frame, raw)) {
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
