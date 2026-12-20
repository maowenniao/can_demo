# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `55f31c03d7df2e5c3ddc48897fe40921bb079818` |
| 短 SHA | `55f31c0` |
| 版本 | `2026.12.20.1` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-20 |

`hello` 和 `ping` 上报的 `fw_version`、`fw_commit` 是带引号的 JSON 字符串。固件里的版本是 `2026.12.20.1`，提交号是 `55f31c0`。这一版在 `452a2f4` 的基础上，回零、校准和主站收发会核对站号、功能码和 CRC；坏帧最多重试 3 次。发送前清掉残留字节，发送不完整就取消本次事务。总线队列满时拒绝普通指令，急停和停止仍可插到队首。分区表和 bootloader 与 `dba017b` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 606352 | `f0d9f36b9896d8c9571d2ee0b5fdc489c506c5066d1911eb173bca258e9d74c4` |
| `gimbal-firmware-55f31c0.zip` | 346819 | `98e9799d12b0d9212b70bfebe88c60432ac29661f8fd78416693923dda911b12` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面的 `version` 对应固件 `fw_version`，`firmware_commit` 对应 `fw_commit`。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
