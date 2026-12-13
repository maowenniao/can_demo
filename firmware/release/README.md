# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `dba017b30c64a112f387c84f49b12d475a63cf2d` |
| 短 SHA | `dba017b` |
| 版本 | `2026.12.13` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-13 |

`hello` 和 `ping` 上报 `fw_version` 与 `fw_commit`。这一版里，停止和急停插到队列前面：正在回零时先发 `0x93`，再发 `0xFC`，然后发 `0xFB`。回零先写超时 `0x95`，`0x96` 每 100 ms 读一次，清零后写左原点 `0x90`、右原点 `0x98` 和限位 `0x99`。舵机运动先把扭矩开关 `129` 写 1，并拒绝 `0–4095` 以外的计数。设中位依次写 `133=0`、`134=4`、`133=1`，再读 `257`。分区表和 bootloader 与 `f48b6a7` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 603136 | `76fac790c447c981da86c9f79dca2023505dc21fe87f03b98669272f17287a0b` |
| `gimbal-firmware-dba017b.zip` | 344917 | `909d6b4cd08f49c2bb6188f4da1cd4f632276aec776cc2862681c6975086829d` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面还有 `version` 和 `notes`。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
