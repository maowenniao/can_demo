#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "bus_scan.h"
#include "calib.h"
#include "geometry.h"
#include "fw_version.h"
#include "host_cmd.h"
#include "modbus_rtu.h"
#include "rail_job.h"

static int g_failed = 0;

static std::vector<uint8_t> with_crc(std::vector<uint8_t> frame) {
  if (frame.size() >= 2) {
    frame.resize(frame.size() - 2);
  }
  const uint16_t crc = modbus::crc16(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return frame;
}

static void expect(bool cond, const char* name) {
  if (!cond) {
    fprintf(stderr, "FAIL %s\n", name);
    ++g_failed;
  }
}

static void expect_quoted_identity(const std::string& json, const char* name) {
  const std::string version = FW_VERSION;
  const std::string commit = FW_COMMIT;
  expect(!version.empty() && version.find('"') == std::string::npos, "fw_version literal is a plain string");
  expect(!commit.empty() && commit.find('"') == std::string::npos, "fw_commit literal is a plain string");
  expect(json.find(std::string("\"fw_version\":") + version) == std::string::npos, "fw_version is not a bare token");
  expect(json.find(std::string("\"fw_commit\":") + commit) == std::string::npos, "fw_commit is not a bare token");
  expect(json.find("\"fw_version\":\"" + version + "\"") != std::string::npos, "fw_version is quoted");
  expect(json.find("\"fw_commit\":\"" + commit + "\"") != std::string::npos, "fw_commit is quoted");
  const std::string path = std::string("/tmp/gimbal_") + name + ".json";
  FILE* file = fopen(path.c_str(), "wb");
  expect(file != nullptr, "json sample file");
  if (file == nullptr) {
    return;
  }
  fwrite(json.data(), 1, json.size(), file);
  fclose(file);
  const std::string command =
      "python3 -c \"import json; d=json.load(open('" + path +
      "')); assert isinstance(d.get('fw_version'), str) and d['fw_version']=='" + version +
      "'; assert isinstance(d.get('fw_commit'), str) and d['fw_commit']=='" + commit + "'\"";
  if (std::system(command.c_str()) != 0) {
    fprintf(stderr, "FAIL %s json: %s\n", name, json.c_str());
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
  hostcmd::Runtime version_runtime;
  auto ping = hostcmd::handle_line(version_runtime, "{\"cmd\":\"ping\"}");
  expect(ping.actions.empty(), "ping has no bus frame");
  expect_quoted_identity(ping.json, "ping");
  expect_quoted_identity(firmware_hello_json(), "hello");
  expect(ping.json.find("\"armed\":false") != std::string::npos, "ping reports armed");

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
  expect(estop.actions.size() == 8, "estop brakes then clears every stepper");
  expect(estop.actions[0].station == 1 && estop.actions[6].station == 4, "stepper stations 1-4");
  expect(estop.actions[0].bytes[1] == 0x06 && estop.actions[0].bytes[3] == 0xFC, "estop is FC");
  expect(hex(estop.actions[0].bytes) == "01 06 00 FC 00 01 88 3A", "stop frame");
  expect(estop.actions[1].bytes[3] == 0xFB && estop.clear_queue && estop.front, "clear status after brake");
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
  step = machine.on_reply(with_crc({1, 0x06, 0, 0xFA, 0, 0, 0, 0}));
  remember(step);
  expect(step.frame[3] == 0x99, "enable limits");
  step = machine.on_reply(with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  remember(step);
  expect(step.frame[1] == 0x10 && step.frame[3] == 0x95, "homing timeout before start");
  step = machine.on_reply(with_crc({1, 0x10, 0, 0x95, 0, 2, 0, 0}));
  remember(step);
  expect(step.frame[1] == 0x10 && step.frame[3] == 0x91 && step.frame[7] == 2, "left limited home only");
  step = machine.on_reply(with_crc({1, 0x10, 0, 0x91, 0, 4, 0, 0}));
  remember(step);
  step = machine.on_reply(with_crc({1, 0x04, 2, 0x00, 1, 0, 0}));
  remember(step);
  expect(step.frame[3] == 0x96 && step.hold_ms == 100, "still polling home status");
  step = machine.on_reply(with_crc({1, 0x04, 2, 0x00, 2, 0, 0}));
  remember(step);
  expect(step.frame[3] == 0x2D, "stall flag stands in for limit alarm");
  step = machine.on_reply(with_crc({1, 0x04, 2, 0x00, 0, 0, 0}));
  remember(step);
  expect(step.frame[3] == 0x2C, "run status cross-check");
  step = machine.on_reply(with_crc({1, 0x04, 2, 0x00, 1, 0, 0}));
  remember(step);
  expect(step.frame.size() > 3 && step.frame[1] == 0x06 && step.frame[3] == 0xF8, "zero position after backoff");
  step = machine.on_reply(with_crc({1, 0x06, 0, 0xF8, 0, 1, 0, 0}));
  remember(step);
  expect(step.send && step.frame[3] == 0x90, "left origin is zero after clear");
  step = machine.on_reply(with_crc({1, 0x10, 0, 0x90, 0, 2, 0, 0}));
  remember(step);
  expect(step.send && step.frame[3] == 0x98, "right origin follows travel");
  step = machine.on_reply(with_crc({1, 0x10, 0, 0x98, 0, 2, 0, 0}));
  remember(step);
  expect(step.send && step.frame[3] == 0x99, "limits stay enabled");
  step = machine.on_reply(with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  remember(step);
  expect(step.finished && !step.send && step.mark_homed && step.home_dir == 0, "calib records the left zero");
  expect(step.message.find("请先设置零位") != std::string::npos, "servo stays put");
  for (uint8_t station : stations) {
    expect(station != 2 && station != 3 && station != 4 && station != 12 && station != 13 && station != 14,
           "other gimbals idle");
  }
  auto retired = hostcmd::handle_line(runtime, "{\"cmd\":\"config\",\"target\":\"gimbal\",\"gimbal\":1,\"servo_station\":5}");
  expect(retired.actions.empty() && retired.json.find("bad_station") != std::string::npos, "stations 5-8 rejected");
  auto g4 = hostcmd::handle_line(runtime, "{\"cmd\":\"servo\",\"gimbal\":4,\"op\":\"read\",\"reg\":128,\"count\":1}");
  expect(g4.actions.size() == 1 && g4.actions[0].station == 14, "G4 servo station is 14");

  auto reply_of = [](uint8_t station, uint8_t func) {
    std::vector<uint8_t> frame = {station, func, 2, 0x00, 0x01};
    const uint16_t crc = modbus::crc16(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
    return frame;
  };
  hostcmd::Runtime scan_runtime;
  for (int i = 0; i < 4; ++i) {
    scan_runtime.gimbal[i].position_reg_set = true;
    scan_runtime.gimbal[i].position_reg = 257;
  }
  auto scan_cmd = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"scan\"}");
  expect(scan_cmd.start_scan && scan_cmd.actions.empty() && scan_runtime.scanning, "scan command is read-only");
  auto during = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"read_pos\"}");
  expect(during.actions.empty() && during.json.find("scan_busy") != std::string::npos, "no poll during scan");

  busscan::Scanner scanner;
  scanner.start(scan_runtime);
  std::string started_event;
  expect(scanner.take_event(started_event) && started_event.find("\"evt\":\"devices\"") != std::string::npos,
         "scan publishes devices");
  const uint8_t up_stations[] = {1, 11, 3, 13};
  auto station_up = [&](uint8_t station) {
    for (uint8_t item : up_stations) {
      if (item == station) {
        return true;
      }
    }
    return false;
  };
  int probes = 0;
  while (scanner.active() && probes < 40) {
    std::vector<uint8_t> frame;
    expect(scanner.next_frame(frame), "scan frame");
    expect(frame.size() > 5 && (frame[1] == 0x03 || frame[1] == 0x04), "scan is read only");
    expect(frame[0] != 0, "scan does not broadcast");
    if (frame[1] == 0x04) {
      expect(frame[2] == 0x00 && frame[3] == 0x2F && frame[5] == 0x01, "stepper probe is 0x2F");
    } else {
      expect(frame[2] == 0x01 && frame[3] == 0x01 && frame[5] == 0x01, "servo probe uses configured position 257");
    }
    ++probes;
    if (station_up(frame[0])) {
      scanner.on_reply(scan_runtime, reply_of(frame[0], frame[1]));
    } else {
      scanner.on_timeout(scan_runtime);
      if (scanner.active() && !scanner.waiting()) {
        std::vector<uint8_t> again;
        expect(scanner.next_frame(again) && again[0] == frame[0], "one retry on the same station");
        ++probes;
        scanner.on_timeout(scan_runtime);
      }
    }
  }
  expect(!scanner.active(), "scan finished");
  std::string done;
  expect(scanner.take_event(done), "final devices event");
  expect(done.find("\"online\":[1,11,3,13]") != std::string::npos, "G1 and G3 online");
  expect(done.find("\"offline\":[2,12,4,14]") != std::string::npos, "G2 and G4 offline");
  expect(done.find("\"state\":\"absent\"") != std::string::npos, "both silent is absent");
  expect(done.find("\"state\":\"fault\"") == std::string::npos, "paired silence is not a fault");
  expect(!scan_runtime.scanning, "scan released");

  auto offline_move = hostcmd::handle_line(
      scan_runtime,
      "{\"cmd\":\"stepper\",\"gimbal\":2,\"op\":\"abs\",\"dir\":0,\"acc\":10,\"speed_rpm\":10,\"pulses\":1}");
  expect(offline_move.actions.empty() && offline_move.json.find("platform_offline") != std::string::npos,
         "offline platform locked");
  auto offline_zero = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"servo\",\"gimbal\":2,\"op\":\"set_center\"}");
  expect(offline_zero.actions.empty() && offline_zero.json.find("platform_offline") != std::string::npos,
         "offline set-zero locked");
  hostcmd::handle_line(scan_runtime, "{\"cmd\":\"arm\"}");
  auto online_move = hostcmd::handle_line(
      scan_runtime,
      "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs\",\"dir\":0,\"acc\":10,\"speed_rpm\":10,\"pulses\":1}");
  expect(online_move.actions.size() == 1 && online_move.actions[0].station == 1, "online platform still moves");
  auto offline_cal = hostcmd::handle_line(
      scan_runtime, "{\"cmd\":\"stepper\",\"gimbal\":4,\"op\":\"calibrate\",\"dir\":0,\"speed_rpm\":100}");
  expect(!offline_cal.start_calib && offline_cal.json.find("platform_offline") != std::string::npos,
         "offline calibrate locked");
  scan_runtime.stepper_link[2] = hostcmd::kLinkUp;
  scan_runtime.servo_link[2] = hostcmd::kLinkDown;
  auto fault = hostcmd::handle_line(
      scan_runtime, "{\"cmd\":\"stepper\",\"gimbal\":3,\"op\":\"calibrate\",\"dir\":0,\"speed_rpm\":100}");
  expect(!fault.start_calib && fault.json.find("platform_fault") != std::string::npos, "half-present platform locked");
  auto fault_read = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"stepper\",\"gimbal\":3,\"op\":\"read_arrived\"}");
  expect(fault_read.actions.empty() && fault_read.json.find("platform_fault") != std::string::npos,
         "fault platform is not polled");
  auto estop_online = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"estop\"}");
  expect(estop_online.actions.size() == 4, "estop skips steppers already known down");
  expect(estop_online.actions[0].station == 1 && estop_online.actions[2].station == 3,
         "online steppers still get the brake, down stations 2 and 4 do not");
  expect(estop_online.abort_scan, "estop aborts a scan");
  scan_runtime.stepper_link[0] = hostcmd::kLinkUp;
  scan_runtime.servo_link[0] = hostcmd::kLinkDown;
  auto fault_stop = hostcmd::handle_line(scan_runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"stop\"}");
  expect(fault_stop.actions.size() == 2 && fault_stop.clear_queue && fault_stop.front, "stop ignores the platform lock");
  expect(fault_stop.actions[0].bytes[3] == 0xFC && fault_stop.actions[1].bytes[3] == 0xFB, "stop is brake then clear");
  expect(fault_stop.json.find("platform_fault") == std::string::npos, "stop is not rejected");

  hostcmd::Runtime bare;
  busscan::Scanner steppers_only;
  steppers_only.start(bare);
  steppers_only.take_event(started_event);
  int stepper_probes = 0;
  bool saw_servo = false;
  while (steppers_only.active() && stepper_probes < 16) {
    std::vector<uint8_t> frame;
    expect(steppers_only.next_frame(frame), "unconfigured servo scan frame");
    if (frame[1] == 0x03) {
      saw_servo = true;
    }
    expect(frame[1] == 0x04, "no servo probe without position_reg");
    steppers_only.on_reply(bare, reply_of(frame[0], frame[1]));
    ++stepper_probes;
  }
  expect(stepper_probes == 4 && !saw_servo, "four stepper probes and no invented servo register");

  std::vector<uint8_t> servo_reply = {11, 0x03, 2, 0x03, 0xE8};
  const uint16_t servo_crc = modbus::crc16(servo_reply.data(), servo_reply.size());
  servo_reply.push_back(static_cast<uint8_t>(servo_crc & 0xFF));
  servo_reply.push_back(static_cast<uint8_t>((servo_crc >> 8) & 0xFF));
  std::vector<uint16_t> words;
  expect(modbus::parse_read_words(servo_reply.data(), servo_reply.size(), 11, 0x03, words) && words.size() == 1 &&
             words[0] == 1000,
         "readback parses one holding register");
  std::vector<uint8_t> exception_reply = {11, 0x83, 0x02, 0, 0};
  expect(!modbus::parse_read_words(exception_reply.data(), exception_reply.size(), 11, 0x03, words),
         "exception is not a value");

  hostcmd::Runtime rail;
  rail.gimbal[0].counts_per_mm_set = true;
  rail.gimbal[0].counts_per_mm = 51200.0 / 30.0;
  hostcmd::handle_line(rail, "{\"cmd\":\"arm\"}");
  auto too_far = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"acc\":10,\"speed_rpm\":20,\"mm\":2000.1}");
  expect(too_far.actions.empty() && too_far.json.find("soft_limit") != std::string::npos, "abs_mm soft limit");
  auto before_home = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"acc\":10,\"speed_rpm\":20,\"mm\":0}");
  expect(before_home.actions.empty() && before_home.json.find("not_homed") != std::string::npos, "abs_mm needs left home");
  auto zeroed = hostcmd::handle_line(rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"zero_pos\"}");
  expect(zeroed.actions.size() == 1 && hex(zeroed.actions[0].bytes) == "01 06 00 F8 00 01 C9 FB", "clear position F8");
  auto homing = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"home_limit\",\"kind\":2,\"dir\":0,\"speed_rpm\":20}");
  expect(homing.actions.size() == 1 && hex(homing.actions[0].bytes) == "01 06 00 99 00 01 98 25", "home enables limits");
  auto home_time = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  expect(home_time.send && home_time.frame[1] == 0x10 && home_time.frame[3] == 0x95, "write homing timeout first");
  expect(railjob::homing_timeout_ms(20, 51200.0 / 30.0) == 300000, "slow home uses the 300 s cap");
  expect(railjob::homing_timeout_ms(100, 51200.0 / 30.0) == 90000, "fast home keeps the 90 s floor");
  auto home_go = railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x95, 0, 2, 0, 0}));
  expect(home_go.send && home_go.frame.size() > 7 && home_go.frame[3] == 0x91 && home_go.frame[7] == 2 &&
             home_go.frame[8] == 0,
         "left limit home uses kind 2 and the chosen direction");
  auto home_poll = railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x91, 0, 4, 0, 0}));
  expect(home_poll.send && home_poll.frame[1] == 0x04 && home_poll.frame[3] == 0x96 && home_poll.hold_ms == 100,
         "poll homing status every 100 ms");
  auto home_running = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 2, 0x00, 1, 0, 0}));
  expect(home_running.send && home_running.frame[3] == 0x96 && home_running.hold_ms == 100, "status 1 keeps polling");
  auto home_done = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 2, 0x00, 2, 0, 0}));
  expect(home_done.send && hex(home_done.frame) == "01 06 00 F8 00 01 C9 FB", "complete home clears position");
  auto home_event = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0xF8, 0, 1, 0, 0}));
  expect(home_event.send && home_event.frame[3] == 0x90, "left origin written as 0");
  auto right_origin = railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x90, 0, 2, 0, 0}));
  expect(right_origin.send && right_origin.frame[3] == 0x98, "right origin uses 2000 mm");
  expect(right_origin.frame.size() > 10 && right_origin.frame[7] == 0xFF, "away direction stores a negative origin");
  auto limits_again = railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x98, 0, 2, 0, 0}));
  expect(limits_again.send && limits_again.frame[3] == 0x99, "limits confirmed after origins");
  auto homed = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  expect(!railjob::shared_machine().active() && rail.homed[0] && rail.home_dir[0] == 0, "runtime remembers the zero");
  expect(homed.message.find("\"evt\":\"homed\"") != std::string::npos &&
             homed.message.find("\"pos_counts\":0") != std::string::npos &&
             homed.message.find("\"away_dir\":1") != std::string::npos,
         "homed event");
  auto at_30 = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"acc\":10,\"speed_rpm\":20,\"mm\":30}");
  expect(at_30.actions.size() == 1 && at_30.actions[0].bytes[1] == 0x06 && at_30.actions[0].bytes[3] == 0x99,
         "abs_mm enables the travel limits first");
  auto read_live = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  expect(read_live.send && read_live.frame[1] == 0x04 && read_live.frame[3] == 0x2A, "then read the live position");
  auto move = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 4, 0x00, 0x00, 0x00, 0x00, 0, 0}));
  expect(move.send && move.frame[1] == 0x10 && move.frame[3] == 0xF3 && move.frame[7] == 1, "away from zero uses dir 1");
  expect(move.frame[11] == 0x00 && move.frame[12] == 0x00 && move.frame[13] == 0xC8 && move.frame[14] == 0x00,
         "30 mm is 51200 relative counts");
  expect(move.message.find("\"direction\":\"away\"") != std::string::npos, "rail_move says away");
  rail.homed[0] = true;
  rail.home_dir[0] = 0;
  auto back = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"acc\":10,\"speed_rpm\":20,\"mm\":0}");
  expect(back.actions.size() == 1 && back.actions[0].bytes[3] == 0x99, "return trip enables limits");
  auto back_read = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  expect(back_read.send && back_read.frame[3] == 0x2A, "return trip reads position again");
  auto toward = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 4, 0xFF, 0xFF, 0x38, 0x00, 0, 0}));
  expect(toward.send && toward.frame[3] == 0xF3 && toward.frame[7] == 0, "toward zero uses the home direction");
  expect(toward.message.find("\"direction\":\"toward\"") != std::string::npos, "rail_move says toward");
  auto stay_read = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs_mm\",\"acc\":10,\"speed_rpm\":20,\"mm\":0}");
  expect(stay_read.actions.size() == 1, "stay still enables limits");
  auto stay_pos = railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  expect(stay_pos.send && stay_pos.frame[3] == 0x2A, "stay still reads position");
  auto stayed = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 4, 0x00, 0x00, 0x00, 0x00, 0, 0}));
  expect(!stayed.send && stayed.message.find("\"direction\":\"stay\"") != std::string::npos, "already at zero does not move");
  auto failed = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"home_limit\",\"kind\":2,\"dir\":1,\"speed_rpm\":20}");
  expect(failed.actions.size() == 1, "second home starts");
  railjob::shared_machine().on_reply(rail, with_crc({1, 0x06, 0, 0x99, 0, 1, 0, 0}));
  railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x95, 0, 2, 0, 0}));
  railjob::shared_machine().on_reply(rail, with_crc({1, 0x10, 0, 0x91, 0, 4, 0, 0}));
  auto missed = railjob::shared_machine().on_reply(rail, with_crc({1, 0x04, 2, 0x00, 3, 0, 0}));
  expect(!missed.send && !railjob::shared_machine().active() && missed.message.find("\"ok\":false") != std::string::npos,
         "status 3 does not mark homed");
  expect(rail.home_dir[0] == 0, "failed home keeps the previous direction");
  auto home_again = hostcmd::handle_line(
      rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"home_limit\",\"kind\":2,\"dir\":0,\"speed_rpm\":100}");
  expect(home_again.actions.size() == 1 && railjob::shared_machine().homing(), "home is active");
  auto halted = hostcmd::handle_line(rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"stop\"}");
  expect(halted.clear_queue && halted.front && halted.actions.size() == 3, "stop while homing sends three frames");
  expect(halted.actions[0].bytes[3] == 0x93 && halted.actions[1].bytes[3] == 0xFC && halted.actions[2].bytes[3] == 0xFB,
         "interrupt, brake, then clear status");
  expect(!railjob::shared_machine().active(), "stop aborts the home job");

  hostcmd::Runtime bad_rail;
  bad_rail.gimbal[0].counts_per_mm_set = true;
  bad_rail.gimbal[0].counts_per_mm = 51200.0 / 30.0;
  hostcmd::handle_line(bad_rail, "{\"cmd\":\"arm\"}");
  auto bad_home = hostcmd::handle_line(
      bad_rail, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"home_limit\",\"kind\":2,\"dir\":0,\"speed_rpm\":20}");
  expect(bad_home.actions.size() == 1 && railjob::shared_machine().active(), "bad reply test starts home");
  auto retry1 = railjob::shared_machine().on_reply(bad_rail, {1, 0x06, 0, 0x99, 0, 1, 0, 0});
  expect(retry1.send && retry1.frame[3] == 0x99 && railjob::shared_machine().active(), "bad crc retries the same step");
  auto retry2 = railjob::shared_machine().on_reply(bad_rail, {2, 0x06, 0, 0x99, 0, 1, 0, 0});
  expect(retry2.send && railjob::shared_machine().active(), "wrong station retries");
  auto retry3 = railjob::shared_machine().on_reply(bad_rail, with_crc({1, 0x04, 2, 0x00, 1, 0, 0}));
  expect(retry3.send && railjob::shared_machine().active(), "wrong function code retries");
  auto rejected = railjob::shared_machine().on_reply(bad_rail, {1, 0x06, 0, 0x99, 0, 1, 0, 0});
  expect(!rejected.send && !railjob::shared_machine().active() &&
             rejected.message.find("校验失败") != std::string::npos,
         "fourth bad reply fails the home job");

  calib::Input bad_input;
  bad_input.gimbal = 1;
  bad_input.stepper = 1;
  bad_input.servo = 11;
  bad_input.dir = 0;
  bad_input.speed_rpm = 100;
  calib::Machine bad_calib;
  bad_calib.start(bad_input);
  auto calib_retry = bad_calib.on_reply({1, 0x06, 0, 0xFA, 0, 0, 0, 0});
  expect(calib_retry.send && calib_retry.frame[3] == 0xFA && bad_calib.active(), "calib bad crc retries enable");
  bad_calib.on_reply({1, 0x06, 0, 0xFA, 0, 0, 0, 0});
  bad_calib.on_reply({1, 0x06, 0, 0xFA, 0, 0, 0, 0});
  auto calib_fail = bad_calib.on_reply({1, 0x06, 0, 0xFA, 0, 0, 0, 0});
  expect(!calib_fail.send && !bad_calib.active() && calib_fail.message.find("校验失败") != std::string::npos,
         "calib gives up after repeated bad replies");

  hostcmd::Runtime misses;
  expect(!busscan::note_station(misses, 1, false) && misses.stepper_link[0] != hostcmd::kLinkDown, "one miss stays");
  busscan::note_station(misses, 1, false);
  expect(busscan::note_station(misses, 1, false) && misses.stepper_link[0] == hostcmd::kLinkDown,
         "third miss marks the stepper offline");
  expect(busscan::note_station(misses, 1, true) && misses.stepper_link[0] == hostcmd::kLinkUp, "a reply restores it");

  hostcmd::Runtime servo_rt;
  servo_rt.armed = true;
  servo_rt.gimbal[0].target_reg_set = true;
  servo_rt.gimbal[0].target_reg = 128;
  servo_rt.gimbal[0].torque_reg_set = true;
  servo_rt.gimbal[0].torque_reg = 129;
  servo_rt.gimbal[0].zero_counts_set = true;
  servo_rt.gimbal[0].zero_counts = 3739;
  servo_rt.gimbal[0].counts_per_rev_set = true;
  servo_rt.gimbal[0].counts_per_rev = 4096;
  auto too_high = hostcmd::handle_line(
      servo_rt, "{\"cmd\":\"servo\",\"gimbal\":1,\"op\":\"angle\",\"theta_deg\":53.13}");
  expect(too_high.actions.empty() && too_high.json.find("counts_range") != std::string::npos &&
             too_high.json.find("4344") != std::string::npos,
         "servo target above 4095 is refused");
  auto within = hostcmd::handle_line(servo_rt, "{\"cmd\":\"servo\",\"gimbal\":1,\"op\":\"angle\",\"theta_deg\":10}");
  expect(within.actions.size() == 2 && within.actions[0].bytes[3] == 0x81 && within.actions[0].bytes[5] == 1,
         "torque switch is turned on before the move");
  expect(within.actions[1].bytes[3] == 0x80, "target position follows the torque enable");

  servo_rt.gimbal[0].lock_reg_set = true;
  servo_rt.gimbal[0].lock_reg = 133;
  servo_rt.gimbal[0].fault_reset_reg_set = true;
  servo_rt.gimbal[0].fault_reset_reg = 134;
  servo_rt.gimbal[0].position_reg_set = true;
  servo_rt.gimbal[0].position_reg = 257;
  auto centered = hostcmd::handle_line(servo_rt, "{\"cmd\":\"servo\",\"gimbal\":1,\"op\":\"set_center\"}");
  expect(centered.actions.size() == 4, "set center writes lock, current, lock, then reads position");
  expect(centered.actions[0].bytes[1] == 0x06 && centered.actions[0].bytes[2] == 0x00 &&
             centered.actions[0].bytes[3] == 133 && centered.actions[0].bytes[5] == 0,
         "set center unlocks register 133");
  expect(centered.actions[1].bytes[1] == 0x06 && centered.actions[1].bytes[3] == 134 && centered.actions[1].bytes[5] == 4,
         "set center writes current position as the midpoint");
  expect(centered.actions[2].bytes[1] == 0x06 && centered.actions[2].bytes[3] == 133 && centered.actions[2].bytes[5] == 1,
         "set center locks register 133");
  expect(centered.actions[3].bytes[1] == 0x03 && centered.actions[3].bytes[2] == 0x01 && centered.actions[3].bytes[3] == 0x01,
         "set center reads position register 257");
  expect(servo_rt.gimbal[0].zero_set && servo_rt.gimbal[0].zero_counts_set &&
             servo_rt.gimbal[0].zero_counts == 2048.0,
         "set center stores the midpoint count");

  if (g_failed) {
    fprintf(stderr, "%d failed\n", g_failed);
    return 1;
  }
  printf("core tests ok\n");
  return 0;
}
