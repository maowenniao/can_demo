#include "host_cmd.h"

#include "bus_scan.h"
#include "calib.h"
#include "fw_version.h"
#include "geometry.h"
#include "json_mini.h"
#include "modbus_rtu.h"
#include "rail_job.h"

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
    gimbal[i].servo_station = 11 + i;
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
                  (runtime.armed ? "true" : "false") + "," + fw_identity_json() + "}";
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
    const bool home_rail = railjob::shared_machine().homing();
    const int home_gimbal = railjob::shared_machine().gimbal();
    const bool home_calib = calib::shared_machine().active();
    const int calib_gimbal = calib::shared_machine().gimbal();
    railjob::shared_machine().abort();
    for (int i = 0; i < 4; ++i) {
      const uint8_t station = runtime.gimbal[i].stepper_station;
      if (!station_ok(station)) {
        result.json = err("bad_station", "步进站号必须是 1–255，禁止广播 0");
        result.actions.clear();
        return result;
      }
      // 扫描后已确认不在线的步进不再发 0xFC/0xFB。否则每台空等 100 ms，
      // 桌面日志会连着出现「这一笔没有等到应答」。尚未扫描的站仍要停。
      if (runtime.stepper_link[i] == kLinkDown) {
        continue;
      }
      const bool this_home = (home_rail && home_gimbal == i + 1) || (home_calib && calib_gimbal == i + 1);
      if (this_home) {
        result.actions.push_back(
            modbus_action(i + 1, station, modbus::write_single(station, 0x0093, 0x0001, kCrc)));
      }
      result.actions.push_back(
          modbus_action(i + 1, station, modbus::write_single(station, 0x00FC, 0x0001, kCrc)));
      result.actions.push_back(
          modbus_action(i + 1, station, modbus::write_single(station, 0x00FB, 0x0001, kCrc)));
      if (runtime.gimbal[i].torque_reg_set && station_ok(runtime.gimbal[i].servo_station) &&
          runtime.servo_link[i] != kLinkDown) {
        const uint8_t servo = static_cast<uint8_t>(runtime.gimbal[i].servo_station);
        result.actions.push_back(modbus_action(
            i + 1, servo, modbus::write_single(servo, runtime.gimbal[i].torque_reg, 0, kCrc)));
      }
    }
    runtime.armed = false;
    runtime.scanning = false;
    result.abort_calib = true;
    result.abort_scan = true;
    result.clear_queue = true;
    result.front = true;
    result.json =
        "{\"evt\":\"ack\",\"cmd\":\"estop\",\"ok\":true,\"armed\":false,\"note\":\"每台步进先刹车再清除状态，"
        "正在回零的先退出回零\"}";
    return result;
  }
  if (cmd == "scan") {
    if (calib::shared_machine().active() || railjob::shared_machine().active()) {
      result.json = err("calib_busy", "正在校准、回零或走到目标，扫描先不开始");
      return result;
    }
    runtime.scanning = true;
    result.start_scan = true;
    result.json = "{\"evt\":\"ack\",\"cmd\":\"scan\",\"ok\":true}";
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
        setup.servo_station = 11 + index;
      } else if (obj.number("servo_station", station)) {
        if (station < 1 || station > 253) {
          result.json = err("bad_station", "舵机站号必须在 1–253，禁止广播 0");
          return result;
        }
        if (station >= 1 && station <= 4) {
          result.json = err("bad_station", "1–4 是步进站号，舵机不能重复");
          return result;
        }
        if (station >= 5 && station <= 8) {
          result.json = err("bad_station", "舵机站号 5–8 已废，现行是 11–14");
          return result;
        }
        setup.servo_station = static_cast<int>(station);
      }
      if (!optional_u16(obj, "target_reg", setup.target_reg_set, setup.target_reg) ||
          !optional_u16(obj, "torque_reg", setup.torque_reg_set, setup.torque_reg) ||
          !optional_u16(obj, "position_reg", setup.position_reg_set, setup.position_reg)) {
        result.json = err("bad_reg", "寄存器地址必须是 0–65535");
        return result;
      }
      if (obj.is_null("target_reg")) {
        setup.target_reg_set = false;
      }
      if (obj.is_null("torque_reg")) {
        setup.torque_reg_set = false;
      }
      if (obj.is_null("position_reg")) {
        setup.position_reg_set = false;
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
      double per_mm = 0;
      if (obj.is_null("counts_per_mm")) {
        setup.counts_per_mm_set = false;
      } else if (obj.number("counts_per_mm", per_mm)) {
        if (!(per_mm > 0)) {
          result.json = err("bad_ratio", "counts_per_mm 必须由实测传动比给出，且大于 0");
          return result;
        }
        setup.counts_per_mm = per_mm;
        setup.counts_per_mm_set = true;
      }
      bool cw = true;
      if (obj.boolean("clockwise_positive", cw)) {
        setup.clockwise_positive = cw;
      }
      bool zero_set = false;
      if (obj.boolean("servo_zero_set", zero_set)) {
        setup.zero_set = zero_set;
      }
      if (!optional_u16(obj, "lock_reg", setup.lock_reg_set, setup.lock_reg) ||
          !optional_u16(obj, "fault_reset_reg", setup.fault_reset_reg_set, setup.fault_reset_reg)) {
        result.json = err("bad_reg", "寄存器地址必须是 0–65535");
        return result;
      }
      if (obj.is_null("lock_reg")) {
        setup.lock_reg_set = false;
      }
      if (obj.is_null("fault_reset_reg")) {
        setup.fault_reset_reg_set = false;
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
    if (op == "stop") {
      const bool this_home =
          (railjob::shared_machine().homing() && railjob::shared_machine().gimbal() == index + 1) ||
          (calib::shared_machine().active() && calib::shared_machine().gimbal() == index + 1);
      if (railjob::shared_machine().active() && railjob::shared_machine().gimbal() == index + 1) {
        railjob::shared_machine().abort();
      }
      if (calib::shared_machine().active() && calib::shared_machine().gimbal() == index + 1) {
        result.abort_calib = true;
      }
      result.clear_queue = true;
      result.front = true;
      if (this_home) {
        result.actions.push_back(
            modbus_action(index + 1, station, modbus::write_single(station, 0x0093, 0x0001, kCrc)));
      }
      result.actions.push_back(
          modbus_action(index + 1, station, modbus::write_single(station, 0x00FC, 0x0001, kCrc)));
      result.actions.push_back(
          modbus_action(index + 1, station, modbus::write_single(station, 0x00FB, 0x0001, kCrc)));
      result.json = ack_adu("stepper", index + 1, station, "stop", result.actions.back().bytes);
      return result;
    }
    if (runtime.scanning) {
      result.json = err("scan_busy", "正在扫描总线，这一笔先不发");
      return result;
    }
    std::string block_code;
    std::string block_message;
    if (busscan::blocked(runtime, index, false, block_code, block_message)) {
      result.json = err(block_code.c_str(), block_message.c_str());
      return result;
    }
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
    } else if (op == "calibrate") {
      if (!runtime.armed) {
        result.json = err("not_armed", "请先解锁");
        return result;
      }
      if (calib::shared_machine().active() && calib::shared_machine().gimbal() != index + 1) {
        result.json = err("calib_busy", "另一台正在校准，这一笔不会带动它");
        return result;
      }
      if (railjob::shared_machine().active()) {
        result.json = err("calib_busy", "正在回零或走到目标，校准先不开始");
        return result;
      }
      double dir = 0;
      double speed = 0;
      if (!obj.number("dir", dir) || !obj.number("speed_rpm", speed) || (dir != 0 && dir != 1) ||
          speed < 1 || speed > 6000) {
        result.json = err("bad_calib", "校准需要方向，以及 1–6000 RPM 的回零速度");
        return result;
      }
      result.start_calib = true;
      result.calib_gimbal = index + 1;
      result.calib_dir = static_cast<uint8_t>(dir);
      result.calib_speed = static_cast<uint16_t>(speed);
      result.json = std::string("{\"evt\":\"ack\",\"cmd\":\"stepper\",\"op\":\"calibrate\",\"ok\":true,\"gimbal\":") +
                    std::to_string(index + 1) + ",\"station\":" + std::to_string(station) +
                    ",\"msg\":\"只校准这一台。近端是左有限位回零\"}";
      return result;
    } else if (op == "save") {
      frame = modbus::write_single(station, 0x0004, 0x0001, kCrc);
    } else if (op == "read_pos") {
      frame = modbus::read_input(station, 0x002A, 2, kCrc);
    } else if (op == "zero_pos") {
      frame = modbus::write_single(station, 0x00F8, 0x0001, kCrc);
    } else if (op == "read_arrived") {
      frame = modbus::read_input(station, 0x0030, 1, kCrc);
    } else if (op == "read_status") {
      frame = modbus::read_input(station, 0x002C, 1, kCrc);
    } else if (op == "read_enable") {
      frame = modbus::read_input(station, 0x002F, 1, kCrc);
    } else if (op == "read_home_params") {
      frame = modbus::read_input(station, 0x0094, 9, kCrc);
    } else if (op == "read_home_status") {
      frame = modbus::read_input(station, 0x0096, 1, kCrc);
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
        result.json = err("bad_home", "回零 mode 只能是手册列出的 0 单圈、1 就近、2 多圈");
        return result;
      }
      frame = modbus::write_single(station, 0x0092, static_cast<uint16_t>(mode), kCrc);
    } else if (op == "home_break") {
      frame = modbus::write_single(station, 0x0093, 0x0001, kCrc);
    } else if (op == "limits") {
      double enabled = 0;
      if (!obj.number("enabled", enabled) || (enabled != 0 && enabled != 1)) {
        result.json = err("bad_limits", "左右限位只能写 0 关闭或 1 开启");
        return result;
      }
      frame = modbus::write_single(station, 0x0099, static_cast<uint16_t>(enabled), kCrc);
    } else if (op == "set_left_origin" || op == "set_right_origin") {
      double counts = 0;
      if (!obj.number("counts", counts) || counts < -2147483648.0 || counts > 2147483647.0) {
        result.json = err("bad_origin", "限位原点是手册中的 int32 计数，不是毫米");
        return result;
      }
      const uint32_t bits = static_cast<uint32_t>(static_cast<int32_t>(counts));
      const uint8_t data[4] = {
          static_cast<uint8_t>((bits >> 24) & 0xFF),
          static_cast<uint8_t>((bits >> 16) & 0xFF),
          static_cast<uint8_t>((bits >> 8) & 0xFF),
          static_cast<uint8_t>(bits & 0xFF),
      };
      frame = modbus::write_multiple(station, op == "set_left_origin" ? 0x0090 : 0x0098, data, 4, kCrc);
    } else if (op == "home_limit") {
      motion = true;
      double kind = 0;
      double dir = 0;
      double speed = 0;
      if (!obj.number("kind", kind) || !obj.number("dir", dir) || !obj.number("speed_rpm", speed)) {
        result.json = err("bad_home", "有限位回零需要 kind、dir、speed_rpm");
        return result;
      }
      if (kind != 2 && kind != 3) {
        result.json = err("unlimited_home", "本项目只用有限位回零：2 左、3 右。0 和 1 是无限位电流顶死，拒绝");
        return result;
      }
      if (dir != 0 && dir != 1) {
        result.json = err("bad_home", "dir 只能是 0 正转或 1 反转");
        return result;
      }
      if (speed < 0 || speed > 6000) {
        result.json = err("bad_home", "回零速度范围是手册的 0–6000 RPM");
        return result;
      }
      if (obj.has("current_ma") && !obj.is_null("current_ma")) {
        result.json = err("unlimited_home", "限位电流只用于无限位回零，本项目不写该字段");
        return result;
      }
      if (kind == 2) {
        if (!runtime.armed) {
          result.json = err("not_armed", "运动被拒绝：请先解锁。急停、停止和读取不受此限");
          return result;
        }
        if (railjob::shared_machine().active() || calib::shared_machine().active()) {
          result.json = err("calib_busy", "正在校准、回零或走到目标，这一笔先不发");
          return result;
        }
        const double per_mm = runtime.gimbal[index].counts_per_mm_set ? runtime.gimbal[index].counts_per_mm : 0;
        const railjob::Output first = railjob::shared_machine().start_home(
            index + 1, station, static_cast<uint8_t>(dir), static_cast<uint16_t>(speed), per_mm);
        result.actions.push_back(modbus_action(index + 1, station, first.frame));
        result.json = ack_adu("stepper", index + 1, station, "home_limit", first.frame);
        return result;
      }
      const uint32_t rpm = static_cast<uint32_t>(speed);
      const uint8_t data[8] = {
          static_cast<uint8_t>(kind),
          static_cast<uint8_t>(dir),
          static_cast<uint8_t>((rpm >> 24) & 0xFF),
          static_cast<uint8_t>((rpm >> 16) & 0xFF),
          static_cast<uint8_t>((rpm >> 8) & 0xFF),
          static_cast<uint8_t>(rpm & 0xFF),
          0,
          0,
      };
      frame = modbus::write_multiple(station, 0x0091, data, 8, kCrc);
    } else if (op == "abs_mm") {
      double acc = 0;
      double speed = 0;
      double mm = 0;
      double supplied_dir = 0;
      if (!obj.number("acc", acc) || !obj.number("speed_rpm", speed)) {
        result.json = err("bad_motion", "毫米运动需要 acc、speed_rpm");
        return result;
      }
      if (obj.has("dir") && !obj.is_null("dir")) {
        if (!obj.number("dir", supplied_dir) || (supplied_dir != 0 && supplied_dir != 1)) {
          result.json = err("bad_motion", "dir 只能是 0（正转）或 1（反转）");
          return result;
        }
      }
      if (!runtime.gimbal[index].counts_per_mm_set) {
        result.json = err("no_mm", "没有实测传动比或两端标定，拒绝把毫米换成计数。51200 只表示一圈");
        return result;
      }
      if (!obj.number("mm", mm)) {
        result.json = err("bad_motion", "毫米运动需要 mm");
        return result;
      }
      if (mm < 0 || mm > 2000) {
        result.json = err("soft_limit", "毫米目标必须在 0–2000。0 是左限位，2000 是右限位");
        return result;
      }
      if (!runtime.homed[index]) {
        result.json = err("not_homed", "请先做左有限位回零，当前位置还没有清零");
        return result;
      }
      if (!runtime.armed) {
        result.json = err("not_armed", "运动被拒绝：请先解锁。急停、停止和读取不受此限");
        return result;
      }
      if (acc < 1 || acc > 200 || speed < 0 || speed > 6000) {
        result.json = err("bad_motion", "正常运行加减速度须为 1–200，0 是直接启动；速度 0–6000 RPM");
        return result;
      }
      if (railjob::shared_machine().active() || calib::shared_machine().active()) {
        result.json = err("calib_busy", "正在校准、回零或走到目标，这一笔先不发");
        return result;
      }
      const railjob::Output first = railjob::shared_machine().start_move(
          index + 1, station, static_cast<uint8_t>(acc), static_cast<uint16_t>(speed), mm,
          runtime.gimbal[index].counts_per_mm);
      result.actions.push_back(modbus_action(index + 1, station, first.frame));
      result.json = ack_adu("stepper", index + 1, station, "abs_mm", first.frame);
      return result;
    } else if (op == "abs" || op == "rel" || op == "abs_rev") {
      motion = true;
      double dir = 0;
      double acc = 0;
      double speed = 0;
      double pulses = 0;
      if (!obj.number("dir", dir) || !obj.number("acc", acc) || !obj.number("speed_rpm", speed)) {
        result.json = err("bad_motion", "位置指令需要 dir、acc、speed_rpm");
        return result;
      }
      if (dir != 0 && dir != 1) {
        result.json = err("bad_motion", "dir 只能是 0（正转）或 1（反转）");
        return result;
      }
      if (op == "abs_rev") {
        double revs = 0;
        if (!obj.number("revs", revs)) {
          result.json = err("bad_motion", "按圈运动需要 revs");
          return result;
        }
        pulses = revs * 51200.0;
      } else if (!obj.number("pulses", pulses)) {
        result.json = err("bad_motion", "计数运动需要 pulses");
        return result;
      }
      if (acc < 1 || acc > 200 || speed < 0 || speed > 6000 || pulses < 0 || pulses > 4294967295.0) {
        result.json = err("bad_motion", "正常运行加减速度须为 1–200，0 是直接启动；速度 0–6000 RPM");
        return result;
      }
      const uint32_t pulse_bits = static_cast<uint32_t>(pulses);
      const uint8_t data[8] = {
          static_cast<uint8_t>(dir),
          static_cast<uint8_t>(acc),
          static_cast<uint8_t>((static_cast<uint16_t>(speed) >> 8) & 0xFF),
          static_cast<uint8_t>(static_cast<uint16_t>(speed) & 0xFF),
          static_cast<uint8_t>((pulse_bits >> 24) & 0xFF),
          static_cast<uint8_t>((pulse_bits >> 16) & 0xFF),
          static_cast<uint8_t>((pulse_bits >> 8) & 0xFF),
          static_cast<uint8_t>(pulse_bits & 0xFF),
      };
      const uint16_t reg = op == "rel" ? 0x00F3 : 0x00F2;
      frame = modbus::write_multiple(station, reg, data, 8, kCrc);
    } else {
      result.json = err("bad_op", "不认识的步进操作");
      return result;
    }
    if (motion && !runtime.armed) {
      result.json = err("not_armed", "运动被拒绝：请先解锁。急停、停止和读取不受此限");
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
    if (runtime.scanning) {
      result.json = err("scan_busy", "正在扫描总线，这一笔先不发");
      return result;
    }
    std::string block_code;
    std::string block_message;
    if (busscan::blocked(runtime, index, true, block_code, block_message)) {
      result.json = err(block_code.c_str(), block_message.c_str());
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
    } else if (op != "read" && op != "write" && op != "torque" && op != "set_center") {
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
        out << ",\"ok\":false,\"counts\":null,\"code\":\"not_armed\",\"msg\":\"角度已算出，未解锁，不下发\"}";
        result.json = out.str();
        return result;
      }
      double delta = theta / 360.0 * setup.counts_per_rev;
      if (!setup.clockwise_positive) {
        delta = -delta;
      }
      long counts = lround(setup.zero_counts + delta);
      const long max_count = setup.counts_per_rev > 1 ? static_cast<long>(setup.counts_per_rev) - 1 : 0;
      if (counts < 0 || counts > max_count) {
        std::ostringstream msg;
        msg << "目标计数 " << counts << " 超出舵机有效范围 0–" << max_count;
        result.json = err("counts_range", msg.str().c_str());
        return result;
      }
      if (setup.torque_reg_set) {
        result.actions.push_back(modbus_action(
            index + 1, station, modbus::write_single(station, setup.torque_reg, 1, kCrc)));
      }
      auto frame = modbus::write_single(station, setup.target_reg, static_cast<uint16_t>(counts), kCrc);
      result.actions.push_back(modbus_action(index + 1, station, frame));
      out << ",\"ok\":true,\"counts\":" << counts << ",\"reg\":" << setup.target_reg << ",\"adu\":\""
          << jsonmini::hex_of(frame.data(), frame.size()) << "\"}";
      result.json = out.str();
      return result;
    }

    if (op == "set_center") {
      if (!runtime.armed) {
        result.json = err("not_armed", "请先解锁");
        return result;
      }
      if (!setup.lock_reg_set || !setup.fault_reset_reg_set || !setup.position_reg_set) {
        result.json = err("uncalibrated", "缺少锁标志、故障复位或当前位置寄存器，不能设中位");
        return result;
      }
      result.actions.push_back(modbus_action(
          index + 1, station, modbus::write_single(station, setup.lock_reg, 0, kCrc)));
      result.actions.push_back(modbus_action(
          index + 1, station, modbus::write_single(station, setup.fault_reset_reg, 4, kCrc)));
      result.actions.push_back(modbus_action(
          index + 1, station, modbus::write_single(station, setup.lock_reg, 1, kCrc)));
      result.actions.push_back(modbus_action(
          index + 1, station, modbus::read_holding(station, setup.position_reg, 1, kCrc)));
      setup.zero_counts = setup.counts_per_rev_set ? setup.counts_per_rev / 2.0 : 2048.0;
      setup.zero_counts_set = true;
      setup.zero_set = true;
      result.json = ack_adu("servo", index + 1, station, "set_center", result.actions[1].bytes);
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
      result.json = err("not_armed", "写寄存器需要先解锁。扭矩写 0 可以在未解锁时发送");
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
