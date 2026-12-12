# 四台双轴云台

这个仓库现在是四台双轴云台工程（桌面程序和 ESP32-S3 固件）。仓库主人于 2026-12-07 要求用这份历史覆盖原先的正点原子 CAN 示例压缩包，不与旧提交合并。

一套控制器带四台独立双轴云台，G1 到 G4。步进是正点原子 PD57S1 的 RS485-PLC 零售版，舵机是飞特 SM45-BL-C002。控制器是微雪 ESP32-S3-RS485-CAN，SKU 32154，板载天线。板上的 CAN 收发器不使用。这不是 RS485-光耦定制版，也不是旧的 CAN 光耦板。

唯一现场总线是板上隔离 RS485，115200 8N1。收发器是 SP3485EN，DE 和 /RE 接到 GPIO21：高电平发送，低电平接收。固件把 UART1 设成硬件半双工，RTS 就是 GPIO21。UART 为 TX=GPIO17、RX=GPIO18。步进站号 G1–G4 = 1–4，舵机站号 G1–G4 = 11–14。2026-12-06 起不再使用舵机站号 5–8。电脑只经 USB-C CDC 用 JSON Lines 和固件说话，桌面程序不直接打 RS485。

摇臂距离模式：

- θ = arcsin(1 − d/l)，θ 为顺时针 0–90°
- d = l·(1 − sin θ)

l 是臂长，d 是端点到直线的剩余间隙。导程、每毫米计数和 C002 寄存器不会被填上猜测值。

左限位是导轨 0 mm，接到 DIR；右限位是 2000 mm，接到 EN。限位低电平触发。PLC 版使用限位时，COM 必须接 3.3–24 V 高电平，并且和开关高电平一致，不要接 GND。开关电压还没确认，文档里不写死 5 V。EN 已经用作右限位，不再把它当 PLC 到位输出；到位只读 Modbus `0x30`。全总线只留两端各一枚 120 Ω，A 对 A、B 对 B，并共地。仍是四台，不是五台。细节见 `docs/calibration.md`。

## 桌面端

### Linux / macOS

`source .venv/bin/activate` 只适用于 Linux 和 macOS。在 Windows PowerShell 里会报「无法将 source 项识别为 cmdlet」。

```bash
cd desktop
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m gimbal_hmi
```

### Windows PowerShell

在 `desktop` 目录下：

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m gimbal_hmi
```

激活成功后，提示符前会出现 `(.venv)`。依赖要在激活之后安装。

若激活提示禁止运行脚本，先运行 `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`，按 Y 确认后再激活。

若找不到 `py`，第一条改用 `python -m venv .venv`。

命令提示符 cmd 下激活用 `.venv\Scripts\activate.bat`。

没有控制器时点「仿真」，或者什么都不连，直接在卡片里算角度。未连接时下发只留在日志里。顶栏「在线升级固件」从 GitHub 的 `firmware/release/manifest.json` 下载当前的 `bootloader.bin`、`partitions.bin` 和 `firmware.bin`，核对每个文件的大小和 SHA256 后再烧录。烧录程序是 esptool，`requirements.txt` 里已经列入。没有安装时界面会提示运行 `py -m pip install esptool`。升级前先在 CDC 下拉框里选中 ESP32-S3 的 COM 口。点「确定」后会停止正在运行的脚本、断开串口，再下载并烧录。完成后等 2–3 秒，再点「连接」。校验对不上或下载失败时不会烧录。同一窗口里有「脚本」页，用来打开、保存和回放 `.gscr`。固件不解释脚本。格式见 `docs/script.md`。

顶栏「已连接设备」列出步进站 1–4（蓝色）和舵机站 11–14（橙色）。点「刷新设备」做一次只读扫描。两台都应答是在线，都不应答是未接入，只有一台应答是异常并锁住该平台。仿真连接后可以勾选哪几台在线。协议见 `docs/host-protocol.md`。

标定对话框里的「从设备读取」只读这一台，不写寄存器，也不需要解锁。平台未接入或异常时不读。舵机当前位置读已保存的当前位置寄存器，默认 257（2026-12-11 实机内存表：固件 2008，舵机版本 2003，发布日期 2022-07-15）。步进位置按手册读 `0x2A`（功能码 0x04，两个寄存器），只显示，不填进每圈脉冲或导程。导程、每圈脉冲、每圈计数和各个寄存器地址都读不出来。站号、每圈 4096 和寄存器地址在空白时按这张内存表填入：G1–G4 站号 11–14，目标位置 128，扭矩开关 129，当前位置 257，锁标志 133，故障复位 134。已经填写的值会保留。θ0、臂长、间隙和角度仍留空。当前位置不会自动变成 θ0，要点「用作 θ0」并确认摇臂已在项目零位，再点保存才写入配置。内存表地址 10 是 ID，读回来的是当前站号数值，不会改写站号这一格。

摇臂卡片上的「回零位」只动这一台舵机，把它送到项目零位 θ = 0°。目标计数是这一台标定的 θ0（`zero_counts`），不写死 2048。下发的是已有的 `angle`，`theta_deg` 为 0，仍写目标位置寄存器。帧里没有转向。工作角度在顺时针 0–90° 内时，回到 0° 的最短路径是逆时针；舵机收到绝对位置后走哪条路，现有文档没有记载，所以不能另外保证方向。未连接、未解锁、平台未接入或异常、目标寄存器 / θ0 / 每圈计数未填、还没点过「设置零位」，或者换算超出 0–65535，都不会下发。急停仍可用。「设置零位」仍然只是把当前位置写成中位，不是这次运动。

直线导轨卡片上可以填「距零点 mm」（例如 30 表示走到距左限位零点 30 mm）和「速度 mm/s」，再点「运动到距零点 mm」。0–2000 mm 以外会拒绝。方向不用手选：先做「左有限位回零」，固件打开两端限位，回到左限位后把当前位置清成 0。「左归零方向」只用于这一次回零。之后走到指定毫米时，固件读当前位置并自动选择离开零点或回到零点。导程仍是丝杆 75 mm/圈。同步带减速比 2.5：电机 2.5 圈，丝杆 1 圈，电机每圈导轨走 30 mm。counts/mm = 51200 / 30 = 5120/3，不收成 1707 或 1706。30 mm 对应 51200 计数。速度 RPM = mm/s × 2，所以 10 mm/s 是 20 RPM。下发的是 `abs_mm`，固件用相对运动寄存器 `0xF3`。未解锁、还没做左限位回零，或该平台未接入/异常时不下发。运动过程中原来的急停仍然可用。已经写进 `hmi.json` 的旧 counts/mm 不会再继续生效。打开时按该台保存的导程、减速比和每圈脉冲重算；文件里没有减速比就按 2.5。标定窗口里直接改这三项，counts/mm 马上跟着变，不必再点重算。减速比、导程或每圈脉冲空着、不是数字或不大于 0 时，不算 counts/mm，也不下发。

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
  firmware/src/host_cmd.cpp firmware/src/calib.cpp firmware/src/bus_scan.cpp firmware/src/rail_job.cpp -lm -o /tmp/gimbal_core_test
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
- 运动要先解锁。解锁和轮询只作用于在线平台。急停向在线步进发立即停止 0xFC，未接入的不进入队列。舵机力矩写 0 只在扭矩寄存器已经配置、并且该舵机在线时发生。
- 上电后以及收到 `scan` 时，步进用功能码 0x04 读使能状态 `0x2F`，舵机用功能码 0x03 读已配置的当前位置寄存器。没配置当前位置寄存器就不探测舵机，不编造地址。每站最多 2 次，间隔至少 2 ms。

正常运行的加减速度是 1–200，0 表示直接启动，固件拒绝。51200 计数等于电机一圈。导程是丝杆 75 mm/圈。减速比 2.5，电机每圈导轨走 30 mm，counts/mm = 51200/30。脚本里的 mm/s 换成 RPM：RPM = mm/s × 2。

还要等实物的项目：限位开关电压、C002 内存表是否适用、C002 针序、终端电阻实际焊在哪几台、隔离地和电源容量。光耦版「COM 接 5 V」只作为旧板历史，不用于这批 RS485-PLC。
