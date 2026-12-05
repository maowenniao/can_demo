#include "host_cmd.h"

#include "geometry.h"
#include "json_mini.h"
#include "modbus_rtu.h"

#include <math.h>

#include <sstream>

namespace hostcmd {
namespace {

constexpr modbus::CrcOrder kCrc = modbus::kCrcLowFirst;

std::string err(const char* code, const char* msg) {
  std::ostringstream out;
  out << "{\"evt\":\"err\",\"ok\":false,\"code\":\"" << code << "\",\"msg\":\""
      << jsonmini::escape(msg) << "\"}";
  return out.str();
}

int gimbal_index(const jsonmini::Object& obj, std::string& error) {
  double value = 0;
  if (!obj.number("gimbal", value)) {
    error = "缺少 gimbal（1–4）";
    return -1;
  }
  int gimbal = static_cast<int>(value);
  if (gimbal < 1 || gimbal > 4 || value != static_cast<double>(gimbal)) {
    error = "gimbal 只能是 1、2、3、4";
    return -1;
  }
  return gimbal - 1;
}

bool optional_u16(const jsonmini::Object& obj, const char* key, bool& set, uint16_t& out) {
  if (!obj.has(key) || obj.is_null(key)) {
    return true;
  }
  double value = 0;
  if (!obj.number(key, value) || value < 0 || value > 65535) {
    return false;
  }
  set = true;
  out = static_cast<uint16_t>(value);
  return true;
}

bool station_ok(int station) {
  return station >= 1 && station <= 255;
}

Action modbus_action(int gimbal, uint8_t station, const std::vector<uint8_t>& frame) {
  Action action;
  action.type = kModbus;
  action.gimbal = gimbal;
  action.station = station;
  action.bytes = frame;
  return action;
}

std::string ack_adu(const char* cmd, int gimbal, uint8_t station, const char* op,
                    const std::vector<uint8_t>& frame) {
  std::ostringstream out;
  out << "{\"evt\":\"ack\",\"cmd\":\"" << cmd << "\",\"ok\":true,\"gimbal\":" << gimbal
      << ",\"station\":" << static_cast<int>(station) << ",\"op\":\"" << op << "\",\"adu\":\""
      << jsonmini::hex_of(frame.data(), frame.size()) << "\"}";
  return out.str();
}

}  // namespace

Runtime::Runtime() {
  for (int i = 0; i < 4; ++i) {
    gimbal[i].stepper_station = static_cast<uint8_t>(i + 1);
    gimbal[i].servo_station = 5 + i;
  }
}

Result handle_line(Runtime& runtime, const std::string& line) {
  Result result;
  jsonmini::Object obj;
  if (!obj.parse(line)) {
    result.json = err("bad_json", obj.error().c_str());
    return result;
  }
  const std::string cmd = obj.str("cmd");
  if (cmd == "ping") {
    result.json = std::string("{\"evt\":\"ack\",\"cmd\":\"ping\",\"ok\":true,\"bus\":\"rs485\",\"armed\":") +
                  (runtime.armed ? "true" : "false") + "}";
    return result;
  }
  if (cmd == "arm") {
    runtime.armed = true;
    result.json = "{\"evt\":\"ack\",\"cmd\":\"arm\",\"ok\":true,\"armed\":true}";
    return result;
  }
  if (cmd == "disarm") {
    runtime.armed = false;
    result.json = "{\"evt\":\"ack\",\"cmd\":\"disarm\",\"ok\":true,\"armed\":false}";
    return result;
  }
  if (cmd == "estop") {
    for (int i = 0; i < 4; ++i) {
      const uint8_t station = runtime.gimbal[i].stepper_station;
      if (!station_ok(station)) {
        result.json = err("bad_station", "步进站号必须是 1–255，禁止广播 0");
        result.actions.clear();
        return result;
      }
      result.actions.push_back(
          modbus_action(i + 1, station, modbus::write_single(station, 0x00FC, 0x0001, kCrc)));
      if (runtime.gimbal[i].torque_reg_set && station_ok(runtime.gimbal[i].servo_station)) {
        const uint8_t servo = static_cast<uint8_t>(runtime.gimbal[i].servo_station);
        result.actions.push_back(modbus_action(
            i + 1, servo, modbus::write_single(servo, runtime.gimbal[i].torque_reg, 0, kCrc)));
      }
    }
    runtime.armed = false;
    result.json =
        "{\"evt\":\"ack\",\"cmd\":\"estop\",\"ok\":true,\"armed\":false,\"note\":\"四台步进站号各发一次 "
        "0xFC；舵机扭矩寄存器未配置的轴不写力矩\"}";
    return result;
  }
  if (cmd == "config") {
    bool crc_high = false;
    if (obj.boolean("crc_high_first", crc_high) && crc_high) {
      result.json = err("crc_order", "总线 CRC 使用手册示例的低字节在前，不切换成高字节在前");
      return result;
    }
    if (obj.str("target") == "gimbal") {
      std::string error;
      int index = gimbal_index(obj, error);
      if (index < 0) {
        result.json = err("bad_gimbal", error.c_str());
        return result;
      }
      GimbalSetup& setup = runtime.gimbal[index];
      double station = 0;
      if (obj.is_null("servo_station")) {
        setup.servo_station = 5 + index;
      } else if (obj.number("servo_station", station)) {
        if (station < 1 || station > 253) {
          result.json = err("bad_station", "舵机站号必须在 1–253，禁止广播 0");
          return result;
        }
        if (station >= 1 && station <= 4) {
          result.json = err("bad_station", "1–4 是步进站号，舵机用 5–8");
          return result;
        }
        setup.servo_station = static_cast<int>(station);
      }
      if (!optional_u16(obj, "target_reg", setup.target_reg_set, setup.target_reg) ||
          !optional_u16(obj, "torque_reg", setup.torque_reg_set, setup.torque_reg)) {
        result.json = err("bad_reg", "寄存器地址必须是 0–65535");
        return result;
      }
      if (obj.is_null("target_reg")) {
        setup.target_reg_set = false;
      }
      if (obj.is_null("torque_reg")) {
        setup.torque_reg_set = false;
      }
      double zero = 0;
      if (obj.is_null("zero_counts")) {
        setup.zero_counts_set = false;
      } else if (obj.number("zero_counts", zero)) {
        setup.zero_counts = zero;
        setup.zero_counts_set = true;
      }
      double cpr = 0;
      if (obj.is_null("counts_per_rev")) {
        setup.counts_per_rev_set = false;
      } else if (obj.number("counts_per_rev", cpr)) {
        if (!(cpr > 0)) {
          result.json = err("bad_cpr", "counts_per_rev 必须大于 0");
          return result;
        }
        setup.counts_per_rev = cpr;
        setup.counts_per_rev_set = true;
      }
      bool cw = true;
      if (obj.boolean("clockwise_positive", cw)) {
        setup.clockwise_positive = cw;
      }
    }
    result.json = "{\"evt\":\"ack\",\"cmd\":\"config\",\"ok\":true}";
    return result;
  }
  if (cmd == "stepper") {
    std::string error;
    int index = gimbal_index(obj, error);
    if (index < 0) {
      result.json = err("bad_gimbal", error.c_str());
      return result;
    }
    uint8_t station = runtime.gimbal[index].stepper_station;
    if (!station_ok(station)) {
      result.json = err("bad_station", "步进站号必须是 1–255，禁止广播 0");
      return result;
    }
    const std::string op = obj.str("op");
    std::vector<uint8_t> frame;
    bool motion = false;
    if (op == "enable") {
      double en = 0;
      if (!obj.number("en", en) || (en != 0 && en != 1)) {
        result.json = err("bad_en", "使能寄存器 0xFA 的数据只能是 0（使能）或 1（失能）");
        return result;
      }
      frame = modbus::write_single(station, 0x00FA, static_cast<uint16_t>(en), kCrc);
      motion = en == 0;
    } else if (op == "stop") {
      frame = modbus::write_single(station, 0x00FC, 0x0001, kCrc);
    } else if (op == "save") {
      frame = modbus::write_single(station, 0x0004, 0x0001, kCrc);
    } else if (op == "read_pos") {
      frame = modbus::read_input(station, 0x002A, 2, kCrc);
    } else if (op == "set_addr") {
      double newer = 0;
      if (!obj.number("new_addr", newer) || newer < 1 || newer > 255) {
        result.json = err("bad_addr", "新站号范围 1–255，禁止写成广播 0");
        return result;
      }
      frame = modbus::write_single(station, 0x0060, static_cast<uint16_t>(newer), kCrc);
      runtime.gimbal[index].stepper_station = static_cast<uint8_t>(newer);
      station = runtime.gimbal[index].stepper_station;
    } else if (op == "home") {
      motion = true;
      double mode = 0;
      if (!obj.number("mode", mode) || mode < 0 || mode > 2) {
        result.json = err("bad_home", "回零 mode 只能是手册列出的 0、1 或 2");
        return result;
      }
      frame = modbus::write_single(station, 0x0092, static_cast<uint16_t>(mode), kCrc);
    } else if (op == "home_break") {
      frame = modbus::write_single(station, 0x0093, 0x0001, kCrc);
    } else if (op == "abs" || op == "rel") {
      motion = true;
      double dir = 0;
      double acc = 0;
      double speed = 0;
      double pulses = 0;
      if (!obj.number("dir", dir) || !obj.number("acc", acc) || !obj.number("speed_rpm", speed) ||
          !obj.number("pulses", pulses)) {
        result.json = err("bad_motion", "位置指令需要 dir、acc、speed_rpm、pulses");
        return result;
      }
      if (dir != 0 && dir != 1) {
        result.json = err("bad_motion", "dir 只能是 0（正转）或 1（反转）");
        return result;
      }
      if (acc < 0 || acc > 200 || speed < 0 || speed > 6000 || pulses < 0 || pulses > 4294967295.0) {
        result.json = err("bad_motion", "加速度 0–200，速度 0–6000 RPM，脉冲为手册中的 uint32");
        return result;
      }
      const uint8_t data[8] = {
          static_cast<uint8_t>(dir),
          static_cast<uint8_t>(acc),
          static_cast<uint8_t>((static_cast<uint16_t>(speed) >> 8) & 0xFF),
          static_cast<uint8_t>(static_cast<uint16_t>(speed) & 0xFF),
          static_cast<uint8_t>((static_cast<uint32_t>(pulses) >> 24) & 0xFF),
          static_cast<uint8_t>((static_cast<uint32_t>(pulses) >> 16) & 0xFF),
          static_cast<uint8_t>((static_cast<uint32_t>(pulses) >> 8) & 0xFF),
          static_cast<uint8_t>(static_cast<uint32_t>(pulses) & 0xFF),
      };
      frame = modbus::write_multiple(station, op == "abs" ? 0x00F2 : 0x00F3, data, 8, kCrc);
    } else {
      result.json = err("bad_op", "不认识的步进操作");
      return result;
    }
    if (motion && !runtime.armed) {
      result.json = err("not_armed", "运动被拒绝：先武装。急停、停止和读取不受此限");
      return result;
    }
    result.actions.push_back(modbus_action(index + 1, station, frame));
    result.json = ack_adu("stepper", index + 1, station, op.c_str(), frame);
    return result;
  }
  if (cmd == "servo") {
    std::string error;
    int index = gimbal_index(obj, error);
    if (index < 0) {
      result.json = err("bad_gimbal", error.c_str());
      return result;
    }
    GimbalSetup& setup = runtime.gimbal[index];
    if (!station_ok(setup.servo_station)) {
      result.json = err("bad_station", "舵机站号必须是 1–253，禁止广播 0");
      return result;
    }
    const uint8_t station = static_cast<uint8_t>(setup.servo_station);
    const std::string op = obj.str("op");
    double theta = 0;
    bool have_theta = false;
    if (op == "distance") {
      double length = 0;
      double gap = 0;
      if (!obj.number("l_mm", length) || !obj.number("d_mm", gap)) {
        result.json = err("bad_geometry", "距离模式需要 l_mm 与 d_mm");
        return result;
      }
      gimbal::GapResult computed = gimbal::theta_from_gap(length, gap);
      if (!computed.ok) {
        result.json = err("bad_geometry", computed.error);
        return result;
      }
      theta = computed.theta_deg;
      have_theta = true;
    } else if (op == "angle") {
      if (!obj.number("theta_deg", theta) || theta < 0 || theta > 90) {
        result.json = err("bad_geometry", "θ 必须在顺时针 0–90°");
        return result;
      }
      have_theta = true;
    } else if (op != "read" && op != "write" && op != "torque") {
      result.json = err("bad_op", "不认识的舵机操作");
      return result;
    }

    if (have_theta) {
      const bool calibrated =
          setup.target_reg_set && setup.zero_counts_set && setup.counts_per_rev_set;
      std::ostringstream out;
      out << "{\"evt\":\"ack\",\"cmd\":\"servo\",\"gimbal\":" << (index + 1) << ",\"station\":"
          << static_cast<int>(station) << ",\"op\":\"" << jsonmini::escape(op)
          << "\",\"theta_deg\":" << theta;
      if (!calibrated) {
        out << ",\"ok\":false,\"counts\":null,\"code\":\"uncalibrated\","
               "\"msg\":\"已算出角度。目标寄存器、零点计数或每圈计数未配置，不下发\"}";
        result.json = out.str();
        return result;
      }
      if (!runtime.armed) {
        out << ",\"ok\":false,\"counts\":null,\"code\":\"not_armed\",\"msg\":\"角度已算出，未武装，不下发\"}";
        result.json = out.str();
        return result;
      }
      double delta = theta / 360.0 * setup.counts_per_rev;
      if (!setup.clockwise_positive) {
        delta = -delta;
      }
      long counts = lround(setup.zero_counts + delta);
      if (counts < 0 || counts > 65535) {
        result.json = err("counts_range", "换算后的寄存器值超出 0–65535");
        return result;
      }
      auto frame = modbus::write_single(station, setup.target_reg, static_cast<uint16_t>(counts), kCrc);
      result.actions.push_back(modbus_action(index + 1, station, frame));
      out << ",\"ok\":true,\"counts\":" << counts << ",\"reg\":" << setup.target_reg << ",\"adu\":\""
          << jsonmini::hex_of(frame.data(), frame.size()) << "\"}";
      result.json = out.str();
      return result;
    }

    if (op == "read") {
      double reg = 0;
      double count = 1;
      if (!obj.number("reg", reg)) {
        result.json = err("bad_reg", "读取需要寄存器地址 reg");
        return result;
      }
      if (!obj.number("count", count)) {
        count = 1;
      }
      auto frame = modbus::read_holding(station, static_cast<uint16_t>(reg), static_cast<uint16_t>(count), kCrc);
      result.actions.push_back(modbus_action(index + 1, station, frame));
      result.json = ack_adu("servo", index + 1, station, "read", frame);
      return result;
    }
    double reg = 0;
    double value = 0;
    if (op == "torque") {
      if (!setup.torque_reg_set) {
        result.json = err("uncalibrated", "扭矩寄存器未配置，拒绝猜测地址");
        return result;
      }
      if (!obj.number("value", value)) {
        result.json = err("bad_value", "扭矩写入需要 value");
        return result;
      }
      reg = setup.torque_reg;
    } else if (!obj.number("reg", reg) || !obj.number("value", value)) {
      result.json = err("bad_write", "写寄存器需要 reg 与 value");
      return result;
    }
    if (!runtime.armed && !(op == "torque" && value == 0)) {
      result.json = err("not_armed", "写寄存器需要先武装。扭矩写 0 可以在未武装时发送");
      return result;
    }
    auto frame =
        modbus::write_single(station, static_cast<uint16_t>(reg), static_cast<uint16_t>(value), kCrc);
    result.actions.push_back(modbus_action(index + 1, station, frame));
    result.json = ack_adu("servo", index + 1, station, op.c_str(), frame);
    return result;
  }
  result.json = err("bad_cmd", "不认识的 cmd");
  return result;
}

}  // namespace hostcmd
