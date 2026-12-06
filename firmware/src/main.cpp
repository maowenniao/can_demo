#include <Arduino.h>

#include <deque>
#include <string>
#include <vector>

#include "board_config.h"
#include "host_cmd.h"
#include "json_mini.h"

static hostcmd::Runtime g_runtime;
static std::string g_line;
static std::deque<std::vector<uint8_t>> g_queue;
static bool g_busy = false;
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

static void rs485_write(const uint8_t* data, size_t length) {
  Serial1.write(data, length);
  Serial1.flush();
}

static void finish_transaction() {
  g_busy = false;
  g_rx_open = false;
  g_rx.clear();
  g_quiet_until = millis() + BOARD_CMD_GAP_MS;
}

static void poll_master() {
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
    if (!g_queue.empty() && static_cast<int32_t>(millis() - g_quiet_until) >= 0) {
      const std::vector<uint8_t> request = g_queue.front();
      g_queue.pop_front();
      rs485_write(request.data(), request.size());
      g_busy = true;
      g_tx_ms = millis();
      g_rx_open = false;
      g_rx.clear();
    }
    return;
  }
  if (g_rx_open && static_cast<uint32_t>(millis() - g_rx_ms) >= BOARD_CMD_GAP_MS) {
    emit_hex_event("modbus_rx", g_rx.data(), g_rx.size());
    finish_transaction();
    return;
  }
  if (!g_rx_open && static_cast<uint32_t>(millis() - g_tx_ms) >= BOARD_REPLY_TIMEOUT_MS) {
    Serial.println("{\"evt\":\"err\",\"code\":\"modbus_timeout\",\"msg\":\"这一笔没有等到应答\"}");
    finish_transaction();
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(BOARD_RS485_BAUD, SERIAL_8N1, BOARD_RS485_RX, BOARD_RS485_TX);
  Serial.println(
      "{\"evt\":\"hello\",\"fw\":\"0.2.0\",\"board\":\"ESP32-S3-RS485-CAN\",\"sku\":32154,"
      "\"bus\":\"rs485\",\"baud\":115200,\"stepper_stations\":[1,2,3,4],"
      "\"servo_stations\":[11,12,13,14],\"armed\":false,\"cdc\":\"jsonl\"}");
}

void loop() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (!g_line.empty()) {
        hostcmd::Result result = hostcmd::handle_line(g_runtime, g_line);
        Serial.println(result.json.c_str());
        for (const hostcmd::Action& action : result.actions) {
          if (action.type == hostcmd::kModbus && !action.bytes.empty()) {
            g_queue.push_back(action.bytes);
          }
        }
        g_line.clear();
      }
    } else if (g_line.size() < 800) {
      g_line.push_back(ch);
    } else {
      g_line.clear();
      Serial.println("{\"evt\":\"err\",\"code\":\"line_too_long\",\"msg\":\"单行超过 800 字符\"}");
    }
  }
  poll_master();
}
