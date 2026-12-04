# 四台双轴云台

一套控制器带四台独立双轴云台，G1 到 G4。每台有一颗正点原子 PD57S1 闭环步进，和一颗飞特 SM45-BL-C002 总线舵机。控制器是微雪 ESP32-S3-RS485-CAN，SKU 32154，板载天线。

步进走隔离 CAN，四台共用主机发送扩展 ID `0x1000`，从机地址分别是 1、2、3、4。舵机走隔离 RS485 Modbus-RTU。这块板的 RS485 方向是硬件自动切换，固件不操作 DE/RE，也不使用 GPIO21。电脑经 USB CDC 用 JSON Lines 说话。桌面程序用 tkinter、ttkbootstrap 和 pyserial。

摇臂距离模式按已拍板的公式：

- θ = arcsin(1 − d/l)，θ 为顺时针 0–90°
- d = l·(1 − sin θ)

l 是臂长，d 是端点到直线的剩余间隙。没有标定出的导程、每毫米计数和 C002 寄存器不会被填上猜测值。

资料来源和还没合上的厂商冲突见 `docs/source-status.md`、`docs/conflicts.md`。待标定清单见 `docs/calibration.md`。报文见 `docs/host-protocol.md`。

## 桌面端

```bash
cd desktop
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m gimbal_hmi
```

没有控制器时点“仿真”，或者什么都不连，直接在卡片里算角度。未连接时下发只留在日志里。

```bash
cd desktop
PYTHONPATH=. python3 -m pytest
```

## 固件

逻辑测试不依赖 ESP32 工具链：

```bash
g++ -std=c++17 -Wall -Wextra -I firmware/include \
  firmware/test/test_core.cpp \
  firmware/src/pd_frame.cpp firmware/src/geometry.cpp \
  firmware/src/modbus_rtu.cpp firmware/src/json_mini.cpp \
  firmware/src/host_cmd.cpp -lm -o /tmp/gimbal_core_test
/tmp/gimbal_core_test
```

烧录用 PlatformIO，目标是 ESP32-S3、16MB Flash、USB CDC：

```bash
cd firmware
pio run -e esp32-s3-rs485-can
pio run -e esp32-s3-rs485-can -t upload
pio device monitor
```

上电后 CDC 会打出一行 `hello`。UART/CAN 管脚、应答 ID 和 5 ms 静默集中在 `firmware/include/board_config.h`。RS485 方向不占 GPIO。

## 这次做到哪

- CDC JSON Lines、CAN 长帧切片与 5 ms 拼包、Modbus RTU 读写骨架都在固件里。
- 绝对位置帧与官方例程的 14 字节布局一致，包括脉冲数后面那个 0。
- 桌面端有四张云台卡、距离模式计算和示意图，无硬件可以打开。
- 急停会给四台步进发立即停止。舵机卸力只在扭矩寄存器已经配置时发生。

还不能当现场调试完成：记忆压缩包没有挂进构建环境；C002 内存表和针序、导程、机械限位、应答 ID 究竟是不是 `0x6C`，都要实机核对。`docs/conflicts.md` 写了手册“仅标准帧”和例程“扩展帧 0x1000”的差别。
