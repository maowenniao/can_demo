#include <math.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "geometry.h"
#include "host_cmd.h"
#include "modbus_rtu.h"
#include "pd_frame.h"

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
  auto frame = pd::position_mode(pd::kAbsPos, 1, 0, 200, 6000, 10240000);
  expect(hex(frame) == "C5 01 F2 00 C8 17 70 00 9C 40 00 00 E3 5C", "abs layout matches example");
  auto parts = pd::slice_can(frame.data(), frame.size(), 8);
  expect(parts.size() == 2 && parts[0].size() == 8 && parts[1].size() == 6, "slice without header");
  expect(parts[0][0] == 0xC5 && parts[1].back() == 0x5C, "slices are raw bytes");

  pd::CanReassembler reasm(5);
  std::vector<uint8_t> got;
  reasm.push(0, parts[0].data(), parts[0].size());
  expect(!reasm.poll(4, got), "silence not reached");
  reasm.push(4, parts[1].data(), parts[1].size());
  expect(reasm.poll(9, got) && got == frame, "5 ms silence delimits the long frame");

  pd::ParsedFrame parsed;
  expect(pd::parse_one(frame.data(), frame.size(), parsed) && parsed.func == 0xF2, "checksum");

  auto stop = pd::stop_now(1);
  expect(hex(stop) == "C5 01 FC C2 5C", "stop frame");

  gimbal::GapResult gap = gimbal::theta_from_gap(100, 0);
  expect(gap.ok && fabs(gap.theta_deg - 90.0) < 1e-6, "d=0 is 90 deg");
  gap = gimbal::theta_from_gap(100, 100);
  expect(gap.ok && fabs(gap.theta_deg) < 1e-6, "d=l is 0 deg");
  gap = gimbal::theta_from_gap(100, 50);
  expect(gap.ok && fabs(gap.theta_deg - 30.0) < 1e-6, "d=l/2 is 30 deg");
  gimbal::ThetaResult back = gimbal::gap_from_theta(80, gap.theta_deg);
  expect(back.ok && fabs(back.gap_mm - 40.0) < 1e-6, "inverse gap");
  expect(!gimbal::theta_from_gap(0, 0).ok, "reject zero arm");
  expect(!gimbal::gap_from_theta(10, 91).ok, "reject theta over 90");

  auto read = modbus::read_holding(1, 0x0080, 1, modbus::kCrcLowFirst);
  expect(read.size() == 8 && read[0] == 1 && read[1] == 0x03, "modbus read shape");
  expect(modbus::crc_ok(read.data(), read.size(), modbus::kCrcLowFirst), "crc low first");
  expect(!modbus::crc_ok(read.data(), read.size(), modbus::kCrcHighFirst), "crc order is distinct");

  hostcmd::Runtime runtime;
  auto ping = hostcmd::handle_line(runtime, "{\"cmd\":\"ping\"}");
  expect(ping.json.find("\"ok\":true") != std::string::npos && ping.actions.empty(), "ping");
  auto denied = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":1,\"op\":\"abs\",\"dir\":0,\"acc\":0,\"speed_rpm\":10,\"pulses\":1}");
  expect(denied.json.find("not_armed") != std::string::npos && denied.actions.empty(), "motion locked");
  auto estop = hostcmd::handle_line(runtime, "{\"cmd\":\"estop\"}");
  expect(estop.actions.size() == 4 && estop.actions[0].bytes[2] == pd::kStopNow, "estop four steppers");
  hostcmd::handle_line(runtime, "{\"cmd\":\"arm\"}");
  auto moved = hostcmd::handle_line(runtime, "{\"cmd\":\"stepper\",\"gimbal\":2,\"op\":\"abs\",\"dir\":0,\"acc\":0,\"speed_rpm\":10,\"pulses\":1}");
  expect(moved.actions.size() == 1 && moved.actions[0].bytes[1] == 2, "G2 address is 2");
  auto servo = hostcmd::handle_line(runtime, "{\"cmd\":\"servo\",\"gimbal\":1,\"op\":\"distance\",\"l_mm\":100,\"d_mm\":0}");
  expect(servo.actions.empty() && servo.json.find("uncalibrated") != std::string::npos, "no invented counts");
  expect(servo.json.find("90") != std::string::npos, "theta still reported");

  if (g_failed) {
    fprintf(stderr, "%d failed\n", g_failed);
    return 1;
  }
  printf("core tests ok\n");
  return 0;
}
