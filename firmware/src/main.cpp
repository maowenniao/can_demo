#include <Arduino.h>

#include <deque>
#include <string>
#include <vector>

#include "board_config.h"
#include "bus_scan.h"
#include "calib.h"
#include "fw_version.h"
#include "host_cmd.h"
#include "json_mini.h"
#include "modbus_rtu.h"
#include "rail_job.h"

static hostcmd::Runtime g_runtime;
static busscan::Scanner g_scan;
static std::string g_line;
static std::deque<std::vector<uint8_t>> g_queue;
constexpr size_t kQueueMax = 64;
static bool g_busy = false;
static bool g_from_scan = false;
static bool g_read_pending = false;
static uint8_t g_read_fc = 0;
static uint16_t g_read_reg = 0;
static uint8_t g_inflight_station = 0;
static uint8_t g_expect_fc = 0;
static uint32_t g_tx_ms = 0;
static uint32_t g_rx_ms = 0;
static uint32_t g_quiet_until = 0;
static bool g_rx_open = false;
static std::vector<uint8_t> g_rx;

static void emit_hex_event(const char* evt, const uint8_t* data, size_t length) {
  Serial.print("{\"evt\":\"");
  Serial.print(evt);
  Serial.print("\",\"hex\":\"");
  if (data != nullptr && length > 0) {
    Serial.print(jsonmini::hex_of(data, length).c_str());
  }
  Serial.println("\"}");
}

static void service_host_serial();

static void drain_rs485() {
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  g_rx.clear();
  g_rx_open = false;
}

static bool reply_matches_request(const std::vector<uint8_t>& frame) {
  if (frame.size() < 5 || frame[0] != g_inflight_station) {
    return false;
  }
  if (!modbus::crc_ok(frame.data(), frame.size(), modbus::kCrcLowFirst)) {
    return false;
  }
  const uint8_t function = frame[1];
  return function == g_expect_fc || function == static_cast<uint8_t>(g_expect_fc | 0x80);
}

static bool rs485_write(const uint8_t* data, size_t length) {
  // 发送期间继续读 USB，避免 Serial1.flush 堵住时把 CDC 接收缓冲挤满。
  size_t sent = 0;
  const uint32_t start = millis();
  while (sent < length && static_cast<uint32_t>(millis() - start) < 20) {
    service_host_serial();
    const size_t wrote = Serial1.write(data + sent, length - sent);
    sent += wrote;
    if (wrote == 0) {
      delay(0);
    }
  }
  if (sent < length) {
    return false;
  }
  const uint32_t wait_tx = millis();
  while (static_cast<uint32_t>(millis() - wait_tx) < 4) {
    service_host_serial();
    if (Serial1.availableForWrite() >= 128) {
      break;
    }
    delay(0);
  }
  Serial1.flush();
  return true;
}

static uint32_t g_follow_gap_ms = BOARD_CMD_GAP_MS;

static void finish_transaction() {
  g_busy = false;
  g_from_scan = false;
  g_read_pending = false;
  g_inflight_station = 0;
  g_expect_fc = 0;
  g_rx_open = false;
  g_rx.clear();
  g_quiet_until = millis() + g_follow_gap_ms;
  g_follow_gap_ms = BOARD_CMD_GAP_MS;
}

static void note_hold(uint32_t hold_ms) {
  if (hold_ms > g_follow_gap_ms) {
    g_follow_gap_ms = hold_ms;
  }
}

static void remember_read(const std::vector<uint8_t>& request) {
  g_read_pending = false;
  if (request.size() < 8 || (request[1] != 0x03 && request[1] != 0x04)) {
    return;
  }
  if (!modbus::crc_ok(request.data(), request.size(), modbus::kCrcLowFirst)) {
    return;
  }
  g_read_pending = true;
  g_read_fc = request[1];
  g_read_reg = static_cast<uint16_t>((request[2] << 8) | request[3]);
}

static void emit_reg_read(bool answered) {
  if (!g_read_pending) {
    return;
  }
  std::vector<uint16_t> words;
  const bool parsed = answered && modbus::parse_read_words(g_rx.data(), g_rx.size(), g_inflight_station,
                                                          g_read_fc, words);
  Serial.print("{\"evt\":\"reg_read\",\"ok\":");
  Serial.print(parsed ? "true" : "false");
  Serial.print(",\"station\":");
  Serial.print(static_cast<int>(g_inflight_station));
  Serial.print(",\"fc\":");
  Serial.print(static_cast<int>(g_read_fc));
  Serial.print(",\"reg\":");
  Serial.print(g_read_reg);
  if (parsed) {
    Serial.print(",\"values\":[");
    for (size_t i = 0; i < words.size(); ++i) {
      if (i != 0) {
        Serial.print(',');
      }
      Serial.print(words[i]);
    }
    Serial.println("]}");
    return;
  }
  Serial.print(",\"code\":\"");
  Serial.print(answered ? "bad_reply" : "modbus_timeout");
  Serial.println("\",\"msg\":\"这一笔只读没有得到可用数据\"}");
}

static void emit_scan_event() {
  std::string event;
  if (g_scan.take_event(event)) {
    Serial.println(event.c_str());
  }
}

static void fail_incomplete_send() {
  if (railjob::shared_machine().active()) {
    const railjob::Output step = railjob::shared_machine().on_timeout();
    if (!step.message.empty()) {
      Serial.println(step.message.c_str());
    }
  } else if (calib::shared_machine().active()) {
    const calib::Output step = calib::shared_machine().on_timeout();
    if (!step.message.empty()) {
      Serial.println(step.message.c_str());
    }
  }
  Serial.println("{\"evt\":\"err\",\"code\":\"rs485_send\",\"msg\":\"这一帧没有完整发出，本次事务已取消\"}");
  finish_transaction();
}

static void begin_request(const std::vector<uint8_t>& request, bool from_scan) {
  drain_rs485();
  if (!rs485_write(request.data(), request.size())) {
    fail_incomplete_send();
    return;
  }
  g_busy = true;
  g_from_scan = from_scan;
  g_inflight_station = request.empty() ? 0 : request[0];
  g_expect_fc = request.size() > 1 ? request[1] : 0;
  if (from_scan) {
    g_read_pending = false;
  } else {
    remember_read(request);
  }
  g_tx_ms = millis();
  g_rx_open = false;
  g_rx.clear();
}

static void apply_job_step(const std::string& message, bool send, const std::vector<uint8_t>& frame) {
  if (!message.empty()) {
    Serial.println(message.c_str());
  }
  if (send && !frame.empty()) {
    g_queue.push_back(frame);
  }
}

static void note_calib_home(const calib::Output& step) {
  if (!step.mark_homed || step.homed_gimbal < 1 || step.homed_gimbal > 4) {
    return;
  }
  const int index = step.homed_gimbal - 1;
  g_runtime.homed[index] = true;
  g_runtime.home_dir[index] = step.home_dir & 1;
  Serial.print("{\"evt\":\"homed\",\"gimbal\":");
  Serial.print(step.homed_gimbal);
  Serial.print(",\"station\":");
  Serial.print(step.homed_station);
  Serial.print(",\"ok\":true,\"home_dir\":");
  Serial.print(g_runtime.home_dir[index]);
  Serial.print(",\"away_dir\":");
  Serial.print(g_runtime.home_dir[index] ^ 1);
  Serial.println(",\"pos_counts\":0}");
}

static void note_runtime_link(bool up) {
  if (g_inflight_station == 0) {
    return;
  }
  const bool changed = up ? busscan::note_reply(g_runtime, g_inflight_station, g_rx)
                          : busscan::note_station(g_runtime, g_inflight_station, false);
  if (changed && !g_scan.active()) {
    Serial.println(busscan::devices_json(g_runtime).c_str());
  }
}

static void poll_master() {
  service_host_serial();
  while (Serial1.available() > 0) {
    g_rx.push_back(static_cast<uint8_t>(Serial1.read()));
    g_rx_ms = millis();
    g_rx_open = true;
    if (g_rx.size() > 256) {
      emit_hex_event("modbus_overflow", g_rx.data(), g_rx.size());
      g_rx.clear();
      g_rx_open = false;
    }
  }
  if (!g_busy) {
    if (static_cast<int32_t>(millis() - g_quiet_until) >= 0) {
      if (g_scan.active() && !g_scan.waiting()) {
        std::vector<uint8_t> frame;
        if (g_scan.next_frame(frame)) {
          begin_request(frame, true);
          return;
        }
      }
      if (!g_scan.active() && !g_queue.empty()) {
        const std::vector<uint8_t> request = g_queue.front();
        g_queue.pop_front();
        begin_request(request, false);
      }
    }
    return;
  }
  if (g_rx_open && static_cast<uint32_t>(millis() - g_rx_ms) >= BOARD_CMD_GAP_MS) {
    emit_hex_event("modbus_rx", g_rx.data(), g_rx.size());
    if (!reply_matches_request(g_rx)) {
      // 站号、功能码或 CRC 对不上当前请求。丢掉这一帧，继续等到超时，避免迟到应答串台。
      g_rx.clear();
      g_rx_open = false;
      return;
    }
    if (g_from_scan) {
      if (g_scan.waiting()) {
        g_scan.on_reply(g_runtime, g_rx);
        emit_scan_event();
      }
    } else if (calib::shared_machine().active()) {
      const calib::Output step = calib::shared_machine().on_reply(g_rx);
      if (!step.message.empty()) {
        Serial.println(step.message.c_str());
      }
      note_calib_home(step);
      note_hold(step.hold_ms);
      if (step.send) {
        g_queue.push_back(step.frame);
      }
      note_runtime_link(true);
      emit_reg_read(true);
    } else if (railjob::shared_machine().active()) {
      const railjob::Output step = railjob::shared_machine().on_reply(g_runtime, g_rx);
      apply_job_step(step.message, step.send, step.frame);
      note_hold(step.hold_ms);
      note_runtime_link(true);
      emit_reg_read(true);
    } else {
      note_runtime_link(true);
      emit_reg_read(true);
    }
    finish_transaction();
    return;
  }
  if (!g_rx_open && static_cast<uint32_t>(millis() - g_tx_ms) >= BOARD_REPLY_TIMEOUT_MS) {
    if (g_from_scan) {
      if (g_scan.waiting()) {
        g_scan.on_timeout(g_runtime);
        emit_scan_event();
      }
    } else if (calib::shared_machine().active()) {
      const calib::Output step = calib::shared_machine().on_timeout();
      if (!step.message.empty()) {
        Serial.println(step.message.c_str());
      }
      note_runtime_link(false);
      emit_reg_read(false);
    } else if (railjob::shared_machine().active()) {
      const railjob::Output step = railjob::shared_machine().on_timeout();
      apply_job_step(step.message, step.send, step.frame);
      note_runtime_link(false);
      emit_reg_read(false);
    } else {
      note_runtime_link(false);
      Serial.println("{\"evt\":\"err\",\"code\":\"modbus_timeout\",\"msg\":\"这一笔没有等到应答\"}");
      emit_reg_read(false);
    }
    finish_transaction();
  }
}

void setup() {
  // 默认 USB-CDC 接收缓冲大约 256 字节，连发几条 config 就会丢字节、把 JSON 粘成一行。
  // 必须在 begin 之前设置。桌面端也会把每行压短并隔开，两边一起挡住溢出。
  Serial.setRxBufferSize(4096);
  Serial.begin(115200);
  // UART1：TX=GPIO17，RX=GPIO18，RTS=GPIO21。先 begin 装好驱动，再把 RTS 接到方向脚。
  // setMode 只能在驱动安装之后调用。UART_MODE_RS485_HALF_DUPLEX 在本框架的
  // uart_ll_set_mode_rs485_half_duplex 里把 sw_rts 设为 1，空闲时 RTS 输出低电平（接收）；
  // 移位发送期间硬件把 RTS 拉高（发送）。这和 SP3485EN 的 DE 高发送、/RE 低接收一致，所以不反相。
  // 硬件会把高电平保持到停止位移出，比在 write 前后手拉 GPIO21 更不容易切早。
  Serial1.begin(BOARD_RS485_BAUD, SERIAL_8N1, BOARD_RS485_RX, BOARD_RS485_TX);
  if (!Serial1.setPins(BOARD_RS485_RX, BOARD_RS485_TX, -1, BOARD_RS485_EN) ||
      !Serial1.setMode(UART_MODE_RS485_HALF_DUPLEX)) {
    Serial.println("{\"evt\":\"err\",\"code\":\"rs485_mode\",\"msg\":\"GPIO21 半双工方向没有打开\"}");
  }
  const std::string hello = firmware_hello_json();
  Serial.println(hello.c_str());
  g_scan.start(g_runtime);
  emit_scan_event();
}

static void service_host_serial() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (!g_line.empty()) {
        const bool urgent = g_line.find("\"estop\"") != std::string::npos ||
                            g_line.find("\"op\":\"stop\"") != std::string::npos ||
                            g_line.find("\"op\": \"stop\"") != std::string::npos;
        if (!urgent && g_queue.size() >= kQueueMax) {
          Serial.println("{\"evt\":\"err\",\"code\":\"bus_busy\",\"msg\":\"总线发送队列已满，这一笔先不发\"}");
          g_line.clear();
          continue;
        }
        hostcmd::Result result = hostcmd::handle_line(g_runtime, g_line);
        Serial.println(result.json.c_str());
        if (result.abort_calib) {
          calib::shared_machine().abort();
        }
        if (result.abort_scan) {
          g_scan.abort(g_runtime);
        }
        if (result.clear_queue) {
          g_queue.clear();
        }
        if (result.start_scan) {
          g_scan.start(g_runtime);
        }
        emit_scan_event();
        if (result.start_calib) {
          calib::Input input;
          input.gimbal = result.calib_gimbal;
          const hostcmd::GimbalSetup& setup = g_runtime.gimbal[result.calib_gimbal - 1];
          input.stepper = setup.stepper_station;
          input.servo = static_cast<uint8_t>(setup.servo_station);
          input.dir = result.calib_dir;
          input.speed_rpm = result.calib_speed;
          input.counts_per_mm = setup.counts_per_mm_set ? setup.counts_per_mm : 0;
          input.servo_zero_set = setup.zero_set;
          input.target_reg_set = setup.target_reg_set;
          input.target_reg = setup.target_reg;
          const calib::Output step = calib::shared_machine().start(input);
          if (step.send) {
            g_queue.push_back(step.frame);
          }
          if (!step.message.empty()) {
            Serial.println(step.message.c_str());
          }
        }
        if (result.front) {
          for (auto action = result.actions.rbegin(); action != result.actions.rend(); ++action) {
            if (action->type == hostcmd::kModbus && !action->bytes.empty()) {
              g_queue.push_front(action->bytes);
            }
          }
        } else {
          for (const hostcmd::Action& action : result.actions) {
            if (action.type == hostcmd::kModbus && !action.bytes.empty()) {
              g_queue.push_back(action.bytes);
            }
          }
        }
        g_line.clear();
      }
    } else if (g_line.size() < 1200) {
      g_line.push_back(ch);
    } else {
      g_line.clear();
      Serial.println("{\"evt\":\"err\",\"code\":\"line_too_long\",\"msg\":\"单行超过 1200 字符\"}");
    }
  }
}

void loop() {
  service_host_serial();
  poll_master();
}
