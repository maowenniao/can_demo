# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `88f408c2e9a59f632898f46195f528f71546751f` |
| 短 SHA | `88f408c` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-12（firmware.bin 生成于 01:08 UTC） |

这次把 UART1 设成硬件半双工，RTS 接到 GPIO21。SP3485EN 的 DE 和 /RE 都接这只脚：发送时为高，空闲时为低。分区表和 bootloader 与 `3e0a26d` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 591680 | `cfaf9d468be9d098873cc7cd973b77c0a662d59ed5cb368fbffa8b5906c507b0` |
| `gimbal-firmware-88f408c.zip` | 338201 | `83566f71d01a2c5493931b856acb1c2f3e1e45f486e86175f7af93ff27f65426` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面是同一份提交号、烧录参数，以及这三个 bin 的大小和 SHA256。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
