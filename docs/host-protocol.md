# 主机 JSON Lines

USB CDC 上每行一个 JSON 对象，UTF-8，换行结尾。波特率对原生 CDC 通常不起作用，界面仍保留设置。

## 主机到控制器

```json
{"cmd":"ping"}
{"cmd":"arm"}
{"cmd":"disarm"}
{"cmd":"estop"}
{"cmd":"config","target":"gimbal","gimbal":1,"servo_station":null,"target_reg":null,"torque_reg":null,"zero_counts":null,"counts_per_rev":null,"crc_high_first":false}
{"cmd":"stepper","gimbal":1,"op":"abs","dir":0,"acc":0,"speed_rpm":10,"pulses":100}
{"cmd":"stepper","gimbal":1,"op":"stop"}
{"cmd":"stepper","gimbal":1,"op":"read_pos"}
{"cmd":"stepper","gimbal":1,"op":"set_addr","new_addr":1}
{"cmd":"servo","gimbal":1,"op":"distance","l_mm":100,"d_mm":50}
{"cmd":"servo","gimbal":1,"op":"angle","theta_deg":30}
{"cmd":"servo","gimbal":1,"op":"read","reg":256,"count":1}
```

`gimbal` 为 1–4。步进从机地址上电时是 1–4。`dir` 0 为顺时针，其余值为逆时针，与例程注释一致。`set_addr` 的新地址范围 1–255，0 只作为广播地址，不能设成从机地址。

运动类步进指令和舵机写位置在 `arm` 之前会被拒绝。`stop`、读取、急停，以及扭矩寄存器写 0，不要求武装。

距离模式由固件再算一遍 `θ = arcsin(1 − d/l)`。站号、目标寄存器、零点计数或每圈计数有任一未配置时，应答里带角度，`counts` 为 null，不写 Modbus。

## 控制器到主机

```json
{"evt":"hello","fw":"0.1.0","sku":32154,"armed":false}
{"evt":"ack","cmd":"stepper","ok":true,"gimbal":1,"frame":"C501...5C"}
{"evt":"ack","cmd":"servo","ok":false,"theta_deg":30,"counts":null,"code":"uncalibrated"}
{"evt":"can_frame","ok":true,"addr":1,"func":42,"hex":"..."}
{"evt":"can_other","id":123,"dlc":8}
{"evt":"modbus_rx","hex":"..."}
{"evt":"err","code":"not_armed","msg":"..."}
```

CAN 长帧在扩展 ID `0x1000` 上连发，每片最多 8 字节，没有分片头。接收端只拼接应答 ID `0x6C` 上的字节，总线静默约 5 ms 后定界，再校验 C5…5C。
