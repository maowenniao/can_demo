#pragma once

#include <string>

// 给人看的固件版本。这两个宏必须是干净的 C 字符串字面量，内容本身不含引号。
// 提交号由编译时 -DFW_COMMIT="短SHA" 注入；宿主测试或取不到 git 时用 unknown。
#ifndef FW_VERSION
#define FW_VERSION "2026.12.13.1"
#endif

#ifndef FW_COMMIT
#define FW_COMMIT "unknown"
#endif

inline std::string fw_identity_json() {
  return std::string("\"fw_version\":\"") + FW_VERSION + "\",\"fw_commit\":\"" + FW_COMMIT + "\"";
}

inline std::string firmware_hello_json() {
  return std::string("{\"evt\":\"hello\",\"fw\":\"0.2.0\",") + fw_identity_json() +
         ",\"board\":\"ESP32-S3-RS485-CAN\",\"sku\":32154,"
         "\"bus\":\"rs485\",\"rs485_en\":21,\"baud\":115200,\"stepper_stations\":[1,2,3,4],"
         "\"servo_stations\":[11,12,13,14],\"armed\":false,\"cdc\":\"jsonl\"}";
}
