#pragma once

// 微雪 ESP32-S3-RS485-CAN，SKU 32154，板载陶瓷天线。
// 2026-12-05 起现场总线只有隔离 RS485。板上 CAN 收发器不初始化。
// UART 来自微雪例程头文件 WS_GPIO.h：TX=GPIO17，RX=GPIO18。不要改脚。
// Chong 已确认方向由硬件自动切换。固件不配置、不拉动 GPIO21 或任何 DE/RE。

#define BOARD_NAME "ESP32-S3-RS485-CAN"
#define BOARD_SKU 32154

#define BOARD_RS485_TX 17
#define BOARD_RS485_RX 18
#define BOARD_RS485_BAUD 115200

// 正点原子手册：两条完整指令之间至少 2 ms。步进和舵机共用这一间隔。
#define BOARD_CMD_GAP_MS 2u

// 手册没有给出从机应答超时。主站若无限等待，一笔无应答会占死半双工总线。
// 下面的毫秒数只是主站放弃这一笔的上限，不是手册参数。
#define BOARD_REPLY_TIMEOUT_MS 100u

#define BOARD_GIMBAL_COUNT 4
