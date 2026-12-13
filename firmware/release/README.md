# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `108501d73edc0337074f21eaab34d2d1330ed521` |
| 短 SHA | `108501d` |
| 版本 | `2026.12.13.1` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-13 |

`hello` 和 `ping` 上报的 `fw_version`、`fw_commit` 是带引号的 JSON 字符串。这一版修正了上一版把版本号写成裸数字、导致桌面端解析失败的问题。固件里的版本是 `2026.12.13.1`，提交号是 `108501d`。停止、回零限位、舵机扭矩和设中位读回仍包含在内。分区表和 bootloader 与 `dba017b` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 603664 | `a8557e5f926e8589cbe5754ceb6128e3ac90d517f7a19be1d067826e6a0914da` |
| `gimbal-firmware-108501d.zip` | 345246 | `514dea0380ddf1010c7d65c7707292b307dc155576241adef40389e6e63ffa3c` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面的 `version` 对应固件 `fw_version`，`firmware_commit` 对应 `fw_commit`。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
