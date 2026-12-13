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
{"cmd":"scan"}
{"cmd":"config","target":"gimbal","gimbal":1,"position_reg":257}
```

`gimbal` 为 1–4。步进站号是 1–4，舵机站号是 11–14。舵机站号 5–8 已废，固件会拒绝。`dir` 为 0 正转、1 反转。正常运行的加减速度是 1–200，0 会被拒绝。速度 0–6000 RPM。`pulses` 是计数，51200 等于一圈。`abs_mm` 在 `counts_per_mm` 未配置时拒绝。`mm` 还必须落在 0–2000：0 是左限位零点，2000 是右限位。超出这段返回 `soft_limit`，不夹紧。还没做过左限位回零时返回 `not_homed`。桌面「运动到距零点 mm」发的就是这条命令，可以不带 `dir`。固件先读当前位置 `0x2A`，再按与左零点的差值发相对运动 `0xF3`：离开零点用归零方向的反方向，回到零点用归零方向。标定里按台填写减速比，counts/mm = 每圈脉冲 × 减速比 / 导程。导程仍是丝杆 75 mm/圈，默认减速比 2.5，所以默认 counts/mm = 51200/30，速度是 mm/s × 2。固件不自己假设减速比，只用主机传来的 `counts_per_mm`。未解锁、未做左限位回零，或平台未接入/异常时，界面不下发。`home_limit` 的 `kind` 只能是 2（左有限位）或 3（右有限位）。`kind` 为 2 时固件先写 `0x99 = 1` 打开两端限位，再按行程和速度写回零超时 `0x95`（毫秒，限制在 90000–300000），然后发 `0x91`。`0x96` 每 100 ms 读一次，不挡住停止。完成后写 `0xF8 = 1` 把当前位置清零，再写左原点 `0x90 = 0`、右原点 `0x98`（`away_dir` 为 0 时是 `+round(2000 × counts/mm)`，为 1 时取相反数）和 `0x99 = 1`，并上报 `homed`。`abs_mm` 在相对运动前也会先确认 `0x99 = 1`。`limits` 的 `enabled` 为 1 时帧是 `01 06 00 99 00 01 98 25`。`zero_pos` 单独写 `01 06 00 F8 00 01 C9 FB`。到位读 `read_arrived`，寄存器 `0x30`。

`set_addr` 和运动、使能、力矩都不能使用站号 0。

运动类指令，包括步进绝对/相对位置、回零，以及舵机写位置，在 `arm` 之前会被拒绝。界面把这次解锁称为「解锁」。`stop`、`read_pos`、急停，以及扭矩寄存器写 0，不要求先解锁。

`scan` 只做只读探测，不发写指令，也不使用广播地址 0。步进站 1–4 用功能码 0x04 读 `0x2F`（使能状态，和 `read_enable` 相同，手册记载见 `docs/calibration.md`）。舵机站用功能码 0x03 读该台 `config` 里已经写入的 `position_reg`（当前位置）。这个地址没配置时不探测该舵机，应答里把它标成 `unconfigured`。每站最多发送 2 次，两次都超时记为离线。帧与帧之间仍至少 2 ms，单次等待上限仍是 100 ms。正在校准时拒绝开始扫描。

平台按一对站号判断：G1=1+11，G2=2+12，G3=3+13，G4=4+14。两台都应答为 `online`，都不应答为 `absent`（未接入，不是故障），只有一台应答为 `fault`。未接入和异常的平台拒绝运动、校准、设置零位和轮询，错误码是 `platform_offline` 或 `platform_fault`。尚未扫描过的站保持 `unknown`，不按故障处理。运行中要连续 3 次超时或 CRC 失败，才把该站改成离线并再报一次 `devices`。收到一帧正常应答就恢复在线。扫描本身仍是每站最多 2 次。

急停和单台 `stop` 不看平台是否未接入或异常，帧插到队列最前，并先清空尚未发出的队列。正在回零或校准时先发 `0x93` 退出回零，然后发 `0xFC` 立即停止，再发 `0xFB` 清除状态。急停对四台步进都发，不跳过已经标成离线的步进。舵机力矩写 0 仍只在扭矩寄存器已配置并且该舵机在线时发送。

解锁之后，运动和轮询也只发往在线平台。

距离模式由固件再算一遍 `θ = arcsin(1 − d/l)`。目标寄存器、零点计数或每圈计数缺任何一项时，应答里带角度，`counts` 为 null，不写 Modbus。

桌面「回零位」发的是 `{"cmd":"servo","op":"angle","theta_deg":0}`。θ = 0 时增量是 0，写入的计数就是该台 `zero_counts`，不是 2048。这仍是对目标位置寄存器的绝对写（功能码 0x06）。协议里没有舵机转向或运行模式字段，固件不额外组一帧去指定逆时针。项目工作区是顺时针 0–90°，从这段里回到 0° 的最短弧不超过 90°，方向是逆时针；舵机是否一定走最短路径，手册摘录里没有写。界面在未解锁、未设置零位、标定不全，或换算超出 0 到每圈计数减 1（默认 0–4095）时不下发。固件同样拒绝这个范围外的计数，错误码是 `counts_range`，并且在写目标位置前先把扭矩开关写 1。`set_center` 依次写锁标志 0、故障复位 4、锁标志 1，再读当前位置寄存器。固件把 `zero_counts` 记成每圈计数的一半。桌面收到这次读回后写入 θ0 并保存；读回离中位超过 20 个计数时，状态栏说明寄存器可能没生效。未连接或未解锁时，「用作 θ0」不下发，也不把旧的读数抄进 θ0。

## 控制器到主机

```json
{"evt":"hello","fw":"0.2.0","fw_version":"2026.12.13.2","fw_commit":"<短 SHA>","bus":"rs485","rs485_en":21,"baud":115200,"stepper_stations":[1,2,3,4],"servo_stations":[11,12,13,14]}
{"evt":"ack","cmd":"stepper","ok":true,"gimbal":1,"station":1,"op":"abs","adu":"011000F2..."}
{"evt":"ack","cmd":"servo","ok":false,"station":11,"theta_deg":30,"counts":null,"code":"uncalibrated"}
{"evt":"modbus_rx","hex":"..."}
{"evt":"err","code":"modbus_timeout","msg":"这一笔没有等到应答"}
{"evt":"ack","cmd":"scan","ok":true}
{"evt":"devices","online":[1,11,3,13],"offline":[2,12,4,14],"unconfigured":[],"platforms":[{"gimbal":1,"state":"online","stepper":1,"servo":11},{"gimbal":2,"state":"absent","stepper":2,"servo":12},{"gimbal":3,"state":"online","stepper":3,"servo":13},{"gimbal":4,"state":"absent","stepper":4,"servo":14}],"probe":{"stepper_fc":4,"stepper_reg":47,"servo_fc":3,"attempts":2}}
{"evt":"err","ok":false,"code":"platform_offline","msg":"G2 未接入，不下发运动、校准或设置零位"}
{"evt":"err","ok":false,"code":"platform_fault","msg":"G3 只有一台设备应答，接线或站号异常，已锁定"}
```

`devices.stations` 里每个站还有 `role`（`stepper` 或 `servo`）、`gimbal` 和 `state`（`online`、`offline`、`unknown`、`unconfigured`）。舵机项带 `reg`，未配置时为 null。`probe.stepper_reg` 的 47 就是 `0x2F`。

只读应答如果对得上刚发出的功能码 0x03 或 0x04，会再给一行数值，不改变原来的 `modbus_rx` 十六进制。扫描期间的探测不走这一行。

```json
{"evt":"reg_read","ok":true,"station":11,"fc":3,"reg":257,"values":[1000]}
{"evt":"reg_read","ok":false,"station":1,"fc":4,"reg":42,"code":"modbus_timeout","msg":"这一笔只读没有得到可用数据"}
```

`values` 里每个数是一个寄存器，高字节在前。`reg` 42 就是步进位置 `0x2A`。这只是把应答里的数交回桌面，不写任何寄存器，也不要求先解锁。

`adu` 是已经带 CRC 的 Modbus 帧。步进绝对位置是功能码 0x10、寄存器 0x00F2。立即停止是功能码 0x06、寄存器 0x00FC、数据 0x0001。使能是寄存器 0x00FA，数据 0 为使能。读位置是功能码 0x04、寄存器 0x002A、数量 2。舵机读是功能码 0x03。

应答超时 100 ms 写在 `board_config.h`，那是主站放弃等待的上限，手册没有这个数。

脚本文件 `.gscr` 只在电脑上解释。固件不读脚本，仍然只收上面这些单条 JSON。格式见 `docs/script.md`。
