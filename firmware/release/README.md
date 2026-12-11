# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `3e0a26d199feb2c3b7614065134bc23ea43fedc3` |
| 短 SHA | `3e0a26d` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-11（firmware.bin 生成于 14:19 UTC） |

这次把 USB-CDC 接收缓冲加大到 4096 字节，并在 RS485 发送时继续读主机串口，避免连发配置时把 JSON 挤丢。运动指令没有改。分区表和 bootloader 与 `d9b6b6f` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 590592 | `61ff3ca7b5789a4b76f7c079e11994e9ee428f1d38d991b6306e19fd2574a5c8` |
| `gimbal-firmware-3e0a26d.zip` | 337489 | `455b4d5ba910874477da7634924af7f901d21df447d224b36d9588d66b44105a` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
