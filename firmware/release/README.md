# 固件烧录包

这是微雪 ESP32-S3-RS485-CAN（SKU 32154，16 MB Flash）的现成烧录文件。环境名 `esp32-s3-rs485-can`。

| 项 | 值 |
| --- | --- |
| 源码 commit | `3576f33067fe468616595194a51754c163a37405` |
| 短 SHA | `3576f33` |
| 编译命令 | `pio run -e esp32-s3-rs485-can` |
| 编译日期 | 2026-12-09（firmware.bin 生成于 15:13 UTC） |

`main` 在打包时仍停在这次提交，固件源码没有再改，因此沿用该次编译产物，没有重新编译。

## 文件

| 文件 | 大小（字节） | SHA256 |
| --- | ---: | --- |
| `bootloader.bin` | 20096 | `57be7946f0ada18ae40cb1fa1e6794ac903bd97ccc0de06e0291fd2a93431e84` |
| `partitions.bin` | 3072 | `1d9cca96de0fe07ad7fc0648b9878ddecd9ce565e38b589ad20fea698ed4c80c` |
| `firmware.bin` | 589152 | `d4edc42419bdaa288d40df3ddfdc6c563c3beb9a185a11a60efd30edef884602` |
| `gimbal-firmware-3576f33.zip` | 336580 | `c5028d00b0d973d7ccb91ddd7d9fdcca28729704fac185d5b55122c98891f534` |

zip 里只有上面三个 bin，解压后在该目录烧录即可。

## 烧录

分区表未变时不需要 `erase_flash`。把 `COM5` 换成实际 CDC 端口。

```text
py -m esptool --chip esp32s3 --port COM5 --baud 460800 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

地址：`bootloader.bin` 在 `0x0`，`partitions.bin` 在 `0x8000`，`firmware.bin` 在 `0x10000`。
