#include <Arduino.h>
#include <driver/twai.h>

#include <string>
#include <vector>

#include "board_config.h"
#include "host_cmd.h"
#include "json_mini.h"
#include "pd_frame.h"

static hostcmd::Runtime g_runtime;
static pd::CanReassembler g_can(BOARD_CAN_SILENCE_MS);
static std::string g_line;
static std::vector<uint8_t> g_rs485;
static uint32_t g_rs485_last_ms = 0;
static bool g_rs485_open = false;

static void emit_hex_event(const char* evt, const uint8_t* data, size_t length) {
  Serial.print("{\"evt\":\"");
  Serial.print(evt);
  Serial.print("\",\"hex\":\"");
  Serial.print(jsonmini::hex_of(data, length).c_str());
  Serial.println("\"}");
}

static void rs485_write(const uint8_t* data, size_t length) {
  digitalWrite(BOARD_RS485_DE, HIGH);
  delayMicroseconds(200);
  Serial1.write(data, length);
  Serial1.flush();
  delayMicroseconds(200);
  digitalWrite(BOARD_RS485_DE, LOW);
}

static void can_write(const std::vector<uint8_t>& frame) {
  const auto parts = pd::slice_can(frame.data(), frame.size(), 8);
  for (const auto& part : parts) {
    twai_message_t message = {};
    message.identifier = BOARD_CAN_TX_EXT_ID;
    message.extd = 1;
    message.data_length_code = part.size();
    memcpy(message.data, part.data(), part.size());
    twai_transmit(&message, pdMS_TO_TICKS(30));
  }
}

static void poll_can() {
  twai_message_t message;
  while (twai_receive(&message, 0) == ESP_OK) {
    if (message.rtr) {
      continue;
    }
    if (!message.extd) {
      Serial.print("{\"evt\":\"can_std\",\"id\":");
      Serial.print(message.identifier);
      Serial.println(",\"note\":\"收到标准帧，未并入已拍板的扩展帧长包\"}");
      continue;
    }
    if (message.identifier != BOARD_CAN_REPLY_EXT_ID) {
      Serial.print("{\"evt\":\"can_other\",\"id\":");
      Serial.print(message.identifier);
      Serial.print(",\"dlc\":");
      Serial.print(message.data_length_code);
      Serial.println("}");
      continue;
    }
    g_can.push(millis(), message.data, message.data_length_code);
  }
  std::vector<uint8_t> raw;
  if (!g_can.poll(millis(), raw)) {
    return;
  }
  pd::ParsedFrame parsed;
  const bool ok = pd::parse_one(raw.data(), raw.size(), parsed);
  Serial.print("{\"evt\":\"can_frame\",\"ok\":");
  Serial.print(ok ? "true" : "false");
  Serial.print(",\"addr\":");
  Serial.print(parsed.addr);
  Serial.print(",\"func\":");
  Serial.print(parsed.func);
  Serial.print(",\"hex\":\"");
  Serial.print(jsonmini::hex_of(raw.data(), raw.size()).c_str());
  Serial.println("\"}");
}

static void poll_rs485() {
  while (Serial1.available() > 0) {
    g_rs485.push_back(static_cast<uint8_t>(Serial1.read()));
    g_rs485_last_ms = millis();
    g_rs485_open = true;
    if (g_rs485.size() > 256) {
      emit_hex_event("modbus_overflow", g_rs485.data(), g_rs485.size());
      g_rs485.clear();
      g_rs485_open = false;
    }
  }
  if (g_rs485_open && static_cast<uint32_t>(millis() - g_rs485_last_ms) >= 5) {
    emit_hex_event("modbus_rx", g_rs485.data(), g_rs485.size());
    g_rs485.clear();
    g_rs485_open = false;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BOARD_RS485_DE, OUTPUT);
  digitalWrite(BOARD_RS485_DE, LOW);
  Serial1.begin(115200, SERIAL_8N1, BOARD_RS485_RX, BOARD_RS485_TX);

  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
      static_cast<gpio_num_t>(BOARD_CAN_TX), static_cast<gpio_num_t>(BOARD_CAN_RX), TWAI_MODE_NORMAL);
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&general, &timing, &filter) == ESP_OK && twai_start() == ESP_OK) {
    Serial.println(
        "{\"evt\":\"hello\",\"fw\":\"0.1.0\",\"board\":\"ESP32-S3-RS485-CAN\",\"sku\":32154,"
        "\"antenna\":\"onboard\",\"gimbals\":4,\"can_tx_id\":4096,\"can_reply_id\":108,"
        "\"armed\":false,\"cdc\":\"jsonl\"}");
  } else {
    Serial.println("{\"evt\":\"err\",\"code\":\"can_init\",\"msg\":\"TWAI 初始化失败\"}");
  }
}

void loop() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (!g_line.empty()) {
        hostcmd::Result result = hostcmd::handle_line(g_runtime, g_line);
        Serial.println(result.json.c_str());
        for (const hostcmd::Action& action : result.actions) {
          if (action.type == hostcmd::kCan) {
            can_write(action.bytes);
            delay(BOARD_CMD_GAP_MS);
          } else if (action.type == hostcmd::kModbusWrite || action.type == hostcmd::kModbusRead) {
            rs485_write(action.bytes.data(), action.bytes.size());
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
  poll_can();
  poll_rs485();
}
