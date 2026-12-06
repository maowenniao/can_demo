#include <stdio.h>
#include <string.h>

#include <string>

#include "calib.h"
#include "geometry.h"
#include "host_cmd.h"
#include "modbus_rtu.h"

static int g_failed = 0;

static void expect(bool cond, const char* name) {
  if (!cond) {
    fprintf(stderr, "FAIL %s\n", name);
    ++g_failed;
  }
}

static std::string hex(const std::vector<uint8_t>& bytes) {
  static const char* kHex = "0123456789ABCDEF";
  std::string out;
  for (size_t i = 0; i < bytes.size(); ++i) {
    if (i) {
      out.push_back(' ');
    }
    out.push_back(kHex[bytes[i] >> 4]);
    out.push_back(kHex[bytes[i] & 0x0F]);
  }
  return out;
}

int main() {
  auto abs_frame = modbus::write_multiple(
      1, 0x00F2,
      reinterpret_cast<const uint8_t*>("\x00\x64\x07\xD0\x00\x07\xD0\x00"), 8, modbus::kCrcLowFirst);
  expect(hex(abs_frame) == "01 10 00 F2 00 04 08 00 64 07 D0 00 07 D0 00 05 1E",
         "absolute position matches manual");
  auto stop = modbus::write_single(1, 0x00FC, 0x0001, modbus::kCrcLowFirst);
  expect(hex(stop) == "01 06 00 FC 00 01 88 3A", "stop matches manual");
  auto enable = modbus::write_single(1, 0x00FA, 0x0000, modbus::kCrcLowFirst);
  expect(hex(enable) == "01 06 00 FA 00 00 A9 FB", "enable matches manual");
  auto read_pos = modbus::read_input(1, 0x002A, 2, modbus::kCrcLowFirst);
  expect(hex(read_pos) == "01 04 00 2A 00 02 50 03", "read position is function 04");
  auto servo_read = modbus::read_holding(11, 0x0080, 1, modbus::kCrcLowFirst);
  expect(servo_read[1] == 0x03 && servo_read[0] == 11, "servo read stays function 03");

  gimbal::GapResult gap = gimbal::theta_from_gap(100, 50);
  expect(gap.ok && gap.theta_deg > 29.9 && gap.theta_deg < 30.1, "distance mode");

  hostcmd::Runtime runtime;
  auto denied = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs\",\"dir\":0,\"acc\":10,\"speed_rpm\":10,\"pulses\":1}");
  expect(denied.json.find("not_armed") != std::string::npos && denied.actions.empty(), "motion locked");
  hostcmd::handle_line(runtime, "{\"cmd\":\"arm\"}");
  auto direct = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs\",\"dir\":0,\"acc\":0,\"speed_rpm\":10,\"pulses\":1}");
  expect(direct.actions.empty() && direct.json.find("bad_motion") != std::string::npos, "accel 0 refused");
  hostcmd::handle_line(runtime, "{\"cmd\":\"disarm\"}");
  auto broadcast = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"set_addr\",\"new_addr\":0}");
  expect(broadcast.actions.empty() && broadcast.json.find("bad_addr") != std::string::npos, "no broadcast");
  auto estop = hostcmd::handle_line(runtime, "{\"cmd\":\"estop\"}");
  expect(estop.actions.size() == 4, "estop four steppers");
  expect(estop.actions[0].station == 1 && estop.actions[3].station == 4, "stepper stations 1-4");
  expect(estop.actions[0].bytes[1] == 0x06 && estop.actions[0].bytes[3] == 0xFC, "estop is FC");
  expect(hex(estop.actions[0].bytes) == "01 06 00 FC 00 01 88 3A", "stop frame");
  auto limits = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"limits\",\"enabled\":1}");
  expect(limits.actions.size() == 1 && hex(limits.actions[0].bytes) == "01 06 00 99 00 01 98 25", "open both limits");
  auto left = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"set_left_origin\",\"counts\":51200}");
  expect(left.actions.size() == 1 && hex(left.actions[0].bytes) == "01 10 00 90 00 02 04 00 00 C8 00 AD 03", "left origin");
  auto right = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"set_right_origin\",\"counts\":51200}");
  expect(right.actions.size() == 1 && hex(right.actions[0].bytes) == "01 10 00 98 00 02 04 00 00 C8 00 AC A5", "right origin");
  auto unlimited = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"home_limit\",\"kind\":1,\"dir\":0,\"speed_rpm\":200}");
  expect(unlimited.actions.empty() && unlimited.json.find("unlimited_home") != std::string::npos, "unlimited homing refused");
  auto arrived = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"read_arrived\"}");
  expect(arrived.actions.size() == 1 && hex(arrived.actions[0].bytes) == "01 04 00 30 00 01 31 C5", "arrived flag is 0x30");
  auto mm = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"dir\":0,\"acc\":10,\"speed_rpm\":10,\"mm\":1}");
  expect(mm.actions.empty() && mm.json.find("no_mm") != std::string::npos, "mm refused without ratio");
  hostcmd::handle_line(runtime, "{\"cmd\":\"arm\"}");
  auto moved = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":2,\"op\":\"abs\",\"dir\":0,\"acc\":100,\"speed_rpm\":2000,\"pulses\":512000}");
  expect(moved.actions.size() == 1 && moved.actions[0].station == 2 && moved.actions[0].bytes[0] == 2,
         "G2 stepper station is 2");
  expect(moved.actions[0].bytes[1] == 0x10 && moved.actions[0].bytes[3] == 0xF2, "abs uses 10/F2");
  auto servo = hostcmd::handle_line(
      runtime, "{\"cmd\":\"servo\",\"gimbal\":1,\"op\":\"distance\",\"l_mm\":100,\"d_mm\":0}");
  expect(servo.actions.empty() && servo.json.find("uncalibrated") != std::string::npos, "no invented counts");
  expect(servo.json.find("\"station\":11") != std::string::npos, "G1 servo station is 11");
  hostcmd::handle_line(runtime, "{\"cmd\":\"disarm\"}");
  auto locked = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"calibrate\",\"dir\":0,\"speed_rpm\":100}");
  expect(locked.json.find("请先解锁") != std::string::npos && !locked.start_calib, "calibrate needs unlock");
  hostcmd::handle_line(runtime, "{\"cmd\":\"arm\"}");
  auto started = hostcmd::handle_line(
      runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"calibrate\",\"dir\":0,\"speed_rpm\":100}");
  expect(started.start_calib && started.calib_gimbal == 1 && started.actions.empty(), "calibrate starts one gimbal");
  calib::Input input;
  input.gimbal = 1;
  input.stepper = 1;
  input.servo = 11;
  input.dir = 0;
  input.speed_rpm = 100;
  calib::Machine machine;
  std::vector<uint8_t> stations;
  auto remember = [&](const calib::Output& step) {
    if (step.send) {
      stations.push_back(step.station);
      expect(step.station == 1 || step.station == 11, "only this gimbal");
    }
  };
  calib::Output step = machine.start(input);
  remember(step);
  expect(step.frame.size() > 3 && step.frame[1] == 0x06 && step.frame[3] == 0xFA, "enable this stepper");
  step = machine.on_reply({1, 0x06, 0, 0xFA, 0, 0, 0, 0});
  remember(step);
  expect(step.frame[3] == 0x99, "enable limits");
  step = machine.on_reply({1, 0x06, 0, 0x99, 0, 1, 0, 0});
  remember(step);
  expect(step.frame[1] == 0x10 && step.frame[3] == 0x91 && step.frame[7] == 2, "left limited home only");
  step = machine.on_reply({1, 0x10, 0, 0x91, 0, 4, 0, 0});
  remember(step);
  step = machine.on_reply({1, 0x04, 2, 0x00, 1, 0, 0});
  remember(step);
  expect(step.frame[3] == 0x96, "still polling home status");
  step = machine.on_reply({1, 0x04, 2, 0x00, 2, 0, 0});
  remember(step);
  expect(step.frame[3] == 0x2D, "stall flag stands in for limit alarm");
  step = machine.on_reply({1, 0x04, 2, 0x00, 0, 0, 0});
  remember(step);
  expect(step.frame[3] == 0x2C, "run status cross-check");
  step = machine.on_reply({1, 0x04, 2, 0x00, 1, 0, 0});
  remember(step);
  expect(step.finished && !step.send && step.message.find("请先设置零位") != std::string::npos, "servo stays put");
  for (uint8_t station : stations) {
    expect(station != 2 && station != 3 && station != 4 && station != 12 && station != 13 && station != 14,
           "other gimbals idle");
  }
  auto retired = hostcmd::handle_line(runtime, "{\"cmd\":\"config\",\"target\":\"gimbal\",\"gimbal\":1,\"servo_station\":5}");
  expect(retired.actions.empty() && retired.json.find("bad_station") != std::string::npos, "stations 5-8 rejected");
  auto g4 = hostcmd::handle_line(runtime, "{\"cmd\":\"servo\",\"gimbal\":4,\"op\":\"read\",\"reg\":128,\"count\":1}");
  expect(g4.actions.size() == 1 && g4.actions[0].station == 14, "G4 servo station is 14");

  if (g_failed) {
    fprintf(stderr, "%d failed\n", g_failed);
    return 1;
  }
  printf("core tests ok\n");
  return 0;
}
