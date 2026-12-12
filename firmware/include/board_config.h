#pragma once

// 微雪 ESP32-S3-RS485-CAN，SKU 32154，板载陶瓷天线。
// 2026-12-05 起现场总线只有隔离 RS485。板上 CAN 收发器不初始化。
// UART 来自微雪例程头文件 WS_GPIO.h：TX=GPIO17，RX=GPIO18。不要改脚。
// 原理图（ESP32-S3-RS485-CAN-Schematic.pdf）：隔离收发器 U7 是 SP3485EN，
// DE（脚 3）和 /RE（脚 2）经隔离器 U9（π163E31）接到 ESP32-S3 GPIO21（RS485_EN）。
// 高电平发送，低电平接收。微雪规格里的“硬件自动方向”是 UART 半双工模式用 RTS 驱动 GPIO21，
// 不是板外自动方向电路。固件必须把 UART1 的 RTS 配到 GPIO21。

#define BOARD_NAME "ESP32-S3-RS485-CAN"
#define BOARD_SKU 32154

#define BOARD_RS485_TX 17
#define BOARD_RS485_RX 18
#define BOARD_RS485_EN 21
#define BOARD_RS485_BAUD 115200

// 正点原子手册：两条完整指令之间至少 2 ms。步进和舵机共用这一间隔。
#define BOARD_CMD_GAP_MS 2u

// 手册没有给出从机应答超时。主站若无限等待，一笔无应答会占死半双工总线。
// 下面的毫秒数只是主站放弃这一笔的上限，不是手册参数。
#define BOARD_REPLY_TIMEOUT_MS 100u

#define BOARD_GIMBAL_COUNT 4
