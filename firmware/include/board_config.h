#pragma once

// 微雪 ESP32-S3-RS485-CAN，SKU 32154，板载陶瓷天线。
// RS485 的 UART 脚来自公开转述的微雪例程头文件 WS_GPIO.h：TX=GPIO17，RX=GPIO18。
// CAN：TX=GPIO15，RX=GPIO16。
// Chong 已确认：这块板的 RS485 方向是硬件自动切换。固件不配置、不驱动 DE/RE，
// 也不使用 GPIO21 或任何方向控制脚。见 docs/conflicts.md。

#define BOARD_NAME "ESP32-S3-RS485-CAN"
#define BOARD_SKU 32154

#define BOARD_RS485_TX 17
#define BOARD_RS485_RX 18
#define BOARD_CAN_TX 15
#define BOARD_CAN_RX 16

// 已拍板：四台步进共用主机发送扩展 ID。0x6C 作为应答 ID 的出厂默认值保留，
// 改址前逐台单独上电。手册把 0x6C 写成“设置发送 CAN_ID”功能码，冲突已记录。
#define BOARD_CAN_TX_EXT_ID 0x1000u
#define BOARD_CAN_REPLY_EXT_ID 0x6Cu
#define BOARD_CAN_SILENCE_MS 5u
#define BOARD_CAN_BITRATE_KBPS 500
#define BOARD_CMD_GAP_MS 2u

#define BOARD_GIMBAL_COUNT 4
