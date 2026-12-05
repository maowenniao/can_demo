# 四台双轴云台

一套控制器带四台独立双轴云台，G1 到 G4。每台有一颗正点原子 PD57S1 导轨步进，和一颗飞特 SM45-BL-C002 摇臂舵机。控制器是微雪 ESP32-S3-RS485-CAN，SKU 32154，板载天线。板上的 CAN 收发器不使用。

唯一现场总线是板上隔离 RS485，115200 8N1。方向由硬件自动切换，固件不操作 DE/RE，也不使用 GPIO21。UART 为 TX=GPIO17、RX=GPIO18。步进站号 G1–G4 = 1–4，舵机站号 G1–G4 = 5–8。电脑只经 USB-C CDC 用 JSON Lines 和固件说话，桌面程序不直接打 RS485。

摇臂距离模式：

- θ = arcsin(1 − d/l)，θ 为顺时针 0–90°
- d = l·(1 − sin θ)

l 是臂长，d 是端点到直线的剩余间隙。导程、每毫米计数和 C002 寄存器不会被填上猜测值。

现有的 PD57S1 CAN 光耦板不能靠改固件变成 485。需要更换 RS485 版。手册写 RS485-光耦版不零售、须批量定制。若改买 PLC 版，限位和 COM 不得沿用光耦版「5 V、共阳」的接线。全总线只留两端各一枚 120 Ω，A 对 A、B 对 B，并共地。仍是四台，不是五台。细节见 `docs/calibration.md` 和 `docs/conflicts.md`。

## 桌面端

```bash
cd desktop
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m gimbal_hmi
```

没有控制器时点「仿真」，或者什么都不连，直接在卡片里算角度。未连接时下发只留在日志里。

```bash
cd desktop
PYTHONPATH=. python3 -m pytest
```

## 固件

```bash
g++ -std=c++17 -Wall -Wextra -I firmware/include \
  firmware/test/test_core.cpp \
  firmware/src/geometry.cpp \
  firmware/src/modbus_rtu.cpp firmware/src/json_mini.cpp \
  firmware/src/host_cmd.cpp -lm -o /tmp/gimbal_core_test
/tmp/gimbal_core_test
```

烧录：

```bash
cd firmware
pio run -e esp32-s3-rs485-can
pio run -e esp32-s3-rs485-can -t upload
pio device monitor
```

上电后 CDC 会打出一行 `hello`。管脚和 2 ms 指令间隔在 `firmware/include/board_config.h`。

## 投产时先做的事

新的 PD57S1 出厂是私有协议、地址 01H。只接一台，用屏幕菜单切到 Modbus-RTU，再用 Modbus 改站号并保存，确认应答站号变了，才能并到共用总线。手册示例 `01 06 00 69 00 01 98 16` 本身是 Modbus 帧，只对已经在用 Modbus 的从机有效。

## 这次的总线

- 默认路径没有 CAN/TWAI，也不再发送 C5…5C。
- 4 台步进和 4 台舵机的 Modbus 请求串行排队，两条完整指令间隔至少 2 ms。
- 步进读用 0x04，写用 0x06/0x10。舵机读用 0x03，写用 0x06/0x10。
- 运动要先武装。急停向四台步进站号发立即停止 0xFC。舵机力矩写 0 只在扭矩寄存器已经配置时发生。

还要等实物的项目：导程、`counts_per_mm`、C002 内存表是否适用、C002 针序、RS485-PLC 版限位接线、终端电阻实际焊在哪几台、隔离地和电源容量。
