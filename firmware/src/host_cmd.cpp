#include "host_cmd.h"

#include "geometry.h"
#include "json_mini.h"
#include "modbus_rtu.h"
#include "pd_frame.h"

#include <math.h>
#include <stdio.h>

#include <sstream>

namespace hostcmd {
namespace {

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

}  // namespace

Runtime::Runtime() {
  for (int i = 0; i < 4; ++i) {
    gimbal[i].stepper_addr = static_cast<uint8_t>(i + 1);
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
    result.json = std::string("{\"evt\":\"ack\",\"cmd\":\"ping\",\"ok\":true,\"armed\":") +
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
      Action stop;
      stop.type = kCan;
      stop.gimbal = i + 1;
      auto frame = pd::stop_now(runtime.gimbal[i].stepper_addr);
      stop.bytes = frame;
      result.actions.push_back(stop);
      if (runtime.gimbal[i].torque_reg_set && runtime.gimbal[i].servo_station >= 0) {
        Action torque;
        torque.type = kModbusWrite;
        torque.gimbal = i + 1;
        torque.station = static_cast<uint8_t>(runtime.gimbal[i].servo_station);
        torque.reg = runtime.gimbal[i].torque_reg;
        torque.value = 0;
        torque.bytes = modbus::write_single(torque.station, torque.reg, 0,
                                            runtime.crc_order == 1 ? modbus::kCrcHighFirst
                                                                   : modbus::kCrcLowFirst);
        result.actions.push_back(torque);
      }
    }
    runtime.armed = false;
    result.json =
        "{\"evt\":\"ack\",\"cmd\":\"estop\",\"ok\":true,\"armed\":false,\"note\":\"步进已发立即停止；"
        "舵机扭矩寄存器未配置的轴不会写扭矩\"}";
    return result;
  }
  if (cmd == "config") {
    bool crc_high = false;
    if (obj.boolean("crc_high_first", crc_high)) {
      runtime.crc_order = crc_high ? 1 : 0;
    }
    std::string which = obj.str("target");
    if (which == "gimbal") {
      std::string error;
      int index = gimbal_index(obj, error);
      if (index < 0) {
        result.json = err("bad_gimbal", error.c_str());
        return result;
      }
      GimbalSetup& setup = runtime.gimbal[index];
      double station = 0;
      if (obj.is_null("servo_station")) {
        setup.servo_station = -1;
      } else if (obj.number("servo_station", station)) {
        if (station < 0 || station > 253) {
          result.json = err("bad_station", "舵机站号必须在 0–253，或 null");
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
    const uint8_t addr = runtime.gimbal[index].stepper_addr;
    const std::string op = obj.str("op");
    std::vector<uint8_t> frame;
    bool motion = false;
    if (op == "enable") {
      double en = 0;
      if (!obj.number("en", en)) {
        result.json = err("bad_en", "使能字节 en 必须给出。例程注释：0 使能，1 失能");
        return result;
      }
      frame = pd::motor_enable(addr, static_cast<uint8_t>(en));
      motion = static_cast<uint8_t>(en) == 0;
    } else if (op == "stop") {
      frame = pd::stop_now(addr);
    } else if (op == "read_pos") {
      frame = pd::read_simple(addr, pd::kReadPos);
    } else if (op == "read_speed") {
      frame = pd::read_simple(addr, pd::kReadSpeed);
    } else if (op == "read_status") {
      frame = pd::read_simple(addr, pd::kReadMotorStatus);
    } else if (op == "read_version") {
      frame = pd::read_simple(addr, pd::kReadVersion);
    } else if (op == "set_addr") {
      double newer = 0;
      if (!obj.number("new_addr", newer) || newer < 1 || newer > 255) {
        result.json = err("bad_addr", "新从机地址范围 1–255，0 是广播");
        return result;
      }
      frame = pd::set_slave_addr(addr, static_cast<uint8_t>(newer));
      runtime.gimbal[index].stepper_addr = static_cast<uint8_t>(newer);
    } else if (op == "abs" || op == "rel" || op == "speed") {
      motion = true;
      double dir = 0;
      double acc = 0;
      if (!obj.number("dir", dir) || !obj.number("acc", acc)) {
        result.json = err("bad_motion", "需要 dir 与 acc");
        return result;
      }
      if (op == "speed") {
        double rpm = 0;
        if (!obj.number("speed_rpm", rpm)) {
          result.json = err("bad_motion", "速度模式需要 speed_rpm");
          return result;
        }
        frame = pd::speed_mode(addr, static_cast<uint8_t>(dir), static_cast<uint8_t>(acc),
                               static_cast<float>(rpm));
      } else {
        double speed = 0;
        double pulses = 0;
        if (!obj.number("speed_rpm", speed) || !obj.number("pulses", pulses)) {
          result.json = err("bad_motion", "位置模式需要 speed_rpm 与 pulses");
          return result;
        }
        frame = pd::position_mode(op == "abs" ? pd::kAbsPos : pd::kRelPos, addr,
                                  static_cast<uint8_t>(dir), static_cast<uint8_t>(acc),
                                  static_cast<uint16_t>(speed), static_cast<uint32_t>(pulses));
      }
    } else {
      result.json = err("bad_op", "不认识的步进操作");
      return result;
    }
    if (motion && !runtime.armed) {
      result.json = err("not_armed", "运动被拒绝：先武装。急停和读取不受此限");
      return result;
    }
    Action action;
    action.type = kCan;
    action.gimbal = index + 1;
    action.bytes = frame;
    result.actions.push_back(action);
    std::ostringstream out;
    out << "{\"evt\":\"ack\",\"cmd\":\"stepper\",\"ok\":true,\"gimbal\":" << (index + 1)
        << ",\"addr\":" << static_cast<int>(addr) << ",\"op\":\"" << jsonmini::escape(op)
        << "\",\"frame\":\"" << jsonmini::hex_of(frame.data(), frame.size()) << "\"}";
    result.json = out.str();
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
      if (!obj.number("theta_deg", theta)) {
        result.json = err("bad_geometry", "角度模式需要 theta_deg");
        return result;
      }
      if (theta < 0 || theta > 90) {
        result.json = err("bad_geometry", "θ 必须在顺时针 0–90°");
        return result;
      }
      have_theta = true;
    } else if (op == "read" || op == "write" || op == "torque") {
      // handled below
    } else {
      result.json = err("bad_op", "不认识的舵机操作");
      return result;
    }

    if (have_theta) {
      const bool calibrated = setup.servo_station >= 0 && setup.target_reg_set &&
                              setup.zero_counts_set && setup.counts_per_rev_set;
      std::ostringstream out;
      out << "{\"evt\":\"ack\",\"cmd\":\"servo\",\"gimbal\":" << (index + 1) << ",\"op\":\""
          << jsonmini::escape(op) << "\",\"theta_deg\":" << theta;
      if (!calibrated) {
        out << ",\"ok\":false,\"counts\":null,\"code\":\"uncalibrated\","
               "\"msg\":\"已算出角度。站号、目标寄存器、零点计数或每圈计数未配置，不下发\"}";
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
      Action action;
      action.type = kModbusWrite;
      action.gimbal = index + 1;
      action.station = static_cast<uint8_t>(setup.servo_station);
      action.reg = setup.target_reg;
      action.value = static_cast<uint16_t>(counts);
      action.bytes = modbus::write_single(action.station, action.reg, action.value,
                                          runtime.crc_order == 1 ? modbus::kCrcHighFirst
                                                                 : modbus::kCrcLowFirst);
      result.actions.push_back(action);
      out << ",\"ok\":true,\"counts\":" << counts << ",\"reg\":" << setup.target_reg
          << ",\"station\":" << setup.servo_station << ",\"adu\":\""
          << jsonmini::hex_of(action.bytes.data(), action.bytes.size()) << "\"}";
      result.json = out.str();
      return result;
    }

    if (setup.servo_station < 0) {
      result.json = err("no_station", "这台舵机站号还没配置");
      return result;
    }
    auto order = runtime.crc_order == 1 ? modbus::kCrcHighFirst : modbus::kCrcLowFirst;
    if (op == "read") {
      double reg = 0;
      double count = 1;
      if (!obj.number("reg", reg)) {
        result.json = err("bad_reg", "读取需要寄存器地址 reg");
        return result;
      }
      if (obj.number("count", count) == false) {
        count = 1;
      }
      Action action;
      action.type = kModbusRead;
      action.gimbal = index + 1;
      action.station = static_cast<uint8_t>(setup.servo_station);
      action.reg = static_cast<uint16_t>(reg);
      action.value = static_cast<uint16_t>(count);
      action.bytes = modbus::read_holding(action.station, action.reg, action.value, order);
      result.actions.push_back(action);
      std::ostringstream out;
      out << "{\"evt\":\"ack\",\"cmd\":\"servo\",\"ok\":true,\"op\":\"read\",\"gimbal\":" << (index + 1)
          << ",\"adu\":\"" << jsonmini::hex_of(action.bytes.data(), action.bytes.size()) << "\"}";
      result.json = out.str();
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
      result.json = err("not_armed", "写寄存器需要先武装。扭矩写 0 用于卸力，可以在未武装时发送");
      return result;
    }
    Action action;
    action.type = kModbusWrite;
    action.gimbal = index + 1;
    action.station = static_cast<uint8_t>(setup.servo_station);
    action.reg = static_cast<uint16_t>(reg);
    action.value = static_cast<uint16_t>(value);
    action.bytes = modbus::write_single(action.station, action.reg, action.value, order);
    result.actions.push_back(action);
    std::ostringstream out;
    out << "{\"evt\":\"ack\",\"cmd\":\"servo\",\"ok\":true,\"op\":\"" << op << "\",\"gimbal\":"
        << (index + 1) << ",\"adu\":\"" << jsonmini::hex_of(action.bytes.data(), action.bytes.size())
        << "\"}";
    result.json = out.str();
    return result;
  }
  result.json = err("bad_cmd", "不认识的 cmd");
  return result;
}

}  // namespace hostcmd
