# 主机 JSON Lines

电脑只通过 USB-C CDC 和固件说话。每行一个 JSON 对象，UTF-8，换行结尾。桌面程序不打开 RS485。

固件把请求排进一条半双工队列。步进和舵机交替也可以，但同一时刻只有一笔，上一笔结束后至少再等 2 ms。

## 主机到控制器

```json
{"cmd":"ping"}
{"cmd":"arm"}
{"cmd":"disarm"}
{"cmd":"estop"}
{"cmd":"config","target":"gimbal","gimbal":1,"servo_station":11,"target_reg":null,"torque_reg":null,"zero_counts":null,"counts_per_rev":null}
{"cmd":"stepper","gimbal":2,"op":"abs","dir":0,"acc":100,"speed_rpm":2000,"pulses":512000}
{"cmd":"stepper","gimbal":1,"op":"stop"}
{"cmd":"stepper","gimbal":1,"op":"enable","en":0}
{"cmd":"stepper","gimbal":1,"op":"read_pos"}
{"cmd":"stepper","gimbal":1,"op":"set_addr","new_addr":1}
{"cmd":"stepper","gimbal":1,"op":"save"}
{"cmd":"servo","gimbal":1,"op":"distance","l_mm":100,"d_mm":50}
{"cmd":"servo","gimbal":1,"op":"read","reg":128,"count":1}
```

`gimbal` 为 1–4。步进站号是 1–4，舵机站号是 11–14。舵机站号 5–8 已废，固件会拒绝。`dir` 为 0 正转、1 反转。正常运行的加减速度是 1–200，0 会被拒绝。速度 0–6000 RPM。`pulses` 是计数，51200 等于一圈。`abs_mm` 在 `counts_per_mm` 未配置时拒绝。`home_limit` 的 `kind` 只能是 2（左有限位）或 3（右有限位）。`limits` 的 `enabled` 为 1 时帧是 `01 06 00 99 00 01 98 25`。到位读 `read_arrived`，寄存器 `0x30`。

`set_addr` 和运动、使能、力矩都不能使用站号 0。

运动类指令，包括步进绝对/相对位置、回零，以及舵机写位置，在 `arm` 之前会被拒绝。`stop`、`read_pos`、急停，以及扭矩寄存器写 0，不要求武装。

距离模式由固件再算一遍 `θ = arcsin(1 − d/l)`。目标寄存器、零点计数或每圈计数缺任何一项时，应答里带角度，`counts` 为 null，不写 Modbus。

## 控制器到主机

```json
{"evt":"hello","fw":"0.2.0","bus":"rs485","baud":115200,"stepper_stations":[1,2,3,4],"servo_stations":[11,12,13,14]}
{"evt":"ack","cmd":"stepper","ok":true,"gimbal":1,"station":1,"op":"abs","adu":"011000F2..."}
{"evt":"ack","cmd":"servo","ok":false,"station":11,"theta_deg":30,"counts":null,"code":"uncalibrated"}
{"evt":"modbus_rx","hex":"..."}
{"evt":"err","code":"modbus_timeout","msg":"这一笔没有等到应答"}
```

`adu` 是已经带 CRC 的 Modbus 帧。步进绝对位置是功能码 0x10、寄存器 0x00F2。立即停止是功能码 0x06、寄存器 0x00FC、数据 0x0001。使能是寄存器 0x00FA，数据 0 为使能。读位置是功能码 0x04、寄存器 0x002A、数量 2。舵机读是功能码 0x03。

应答超时 100 ms 写在 `board_config.h`，那是主站放弃等待的上限，手册没有这个数。

脚本文件 `.gscr` 只在电脑上解释。固件不读脚本，仍然只收上面这些单条 JSON。格式见 `docs/script.md`。
