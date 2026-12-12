# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `f48b6a72375963753e373c9a3e2691ec736c61ed` |
| 短 SHA | `f48b6a7` |
| 版本 | `2026.12.12` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-12 |

`hello` 和 `ping` 上报 `fw_version` 与 `fw_commit`。固件仍包含左限位回零后 `0xF8` 清零，以及走到指定毫米时先读 `0x2A` 再发 `0xF3`。分区表和 bootloader 与 `fe507e4` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 600384 | `419f8718e7306eefc14af2debcdf8114bddfcb974aa5791b0adb62302259f8c2` |
| `gimbal-firmware-f48b6a7.zip` | 343077 | `9611af14b3d54ad90e1bf89a477ac496c83737631d74f936a3d7fd9c9cc82447` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面还有 `version` 和 `notes`。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
