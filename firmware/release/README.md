# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `452a2f4cd943cdaf0cd16d2950565acf999f6284` |
| 短 SHA | `452a2f4` |
| 版本 | `2026.12.13.2` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-13 |

`hello` 和 `ping` 上报的 `fw_version`、`fw_commit` 是带引号的 JSON 字符串。固件里的版本是 `2026.12.13.2`，提交号是 `452a2f4`。这一版在 `73d0e07` 的基础上，急停不再给扫描后已确认离线的步进发 `0xFC`/`0xFB`。分区表和 bootloader 与 `dba017b` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 603664 | `ee257a02b4d4e7b6769ddec14d8337e7c80df486cc9148771a3b61d3596d31eb` |
| `gimbal-firmware-452a2f4.zip` | 345308 | `d38b17877c7eeacee44e0d36630c92f5a3758c69440937c31f5a4d1a55a718a5` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面的 `version` 对应固件 `fw_version`，`firmware_commit` 对应 `fw_commit`。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
