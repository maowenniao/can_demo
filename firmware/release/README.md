# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `fe507e4d85e7f0064ffe8fe523f0bede02caa96a` |
| 短 SHA | `fe507e4` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-12（firmware.bin 生成于 02:31 UTC） |

这次在左限位回零完成后用 `0xF8` 把当前位置清零。走到指定毫米时先读 `0x2A`，再按与零点的差值发相对运动 `0xF3`。分区表和 bootloader 与 `88f408c` 相同。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 599728 | `8bc635442e6338a2ff08400c7260a904c175d9cb95a5fde23111a831ea16497b` |
| `gimbal-firmware-fe507e4.zip` | 342722 | `fde0c703fa82f52e71a8b4d20e2c21d83c743af9c3b767e61cc3f74b3364decc` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。`manifest.json` 给桌面「在线升级固件」用，里面是同一份提交号、烧录参数，以及这三个 bin 的大小和 SHA256。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
