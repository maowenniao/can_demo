# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `d9b6b6f965f7ac57dab48e5739ad481ec220e4d6` |
| 短 SHA | `d9b6b6f` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-10（firmware.bin 生成于 10:28 UTC） |

这次相对 `3576f33` 只增加了只读应答的数值回传，运动指令没有改。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 590416 | `e592a583bee9b0c6a6c0a2405b941388e95bb9f68bac6b698e7bc01d982be6bd` |
| `gimbal-firmware-d9b6b6f.zip` | 337449 | `c584ab8d2924b14921e933d0d05f38ba7679be5accfca112c26004db6332e071` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
