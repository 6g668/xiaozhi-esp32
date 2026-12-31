# a-dualeye —— A 板双目魔眼固件（基于 AI_EYE）

本目录存放的是：在 **ESP32-S3-N16R8「A 板」** 上，用两块 1.28 寸 GC9A01 圆屏实现"双目魔眼"的板型文件、补丁与可直接烧录的成品固件。

> 注意：这套代码基于 **`SmartArduino/RoPet_ESPS3_AI_EYE`**（小智 + 魔眼）。
> 它 **不能** 直接放进本仓库（`6g668/xiaozhi-esp32`，moji 版本）编译 —— 本仓库没有 `DualScreenDisplay` 类。
> 本目录在这里是**存档 + 归档补丁**用途。

## 硬件（A 板现状）

| 项目 | 型号/引脚 |
|---|---|
| 主控 | ESP32-S3 N16R8（16MB Flash + 8MB Octal PSRAM），44 脚开发板 |
| 麦克风 | INMP441：WS=GPIO6、SCK=GPIO5、SD=GPIO4、**L/R 接 GND** |
| 功放 | MAX98357A：DIN=GPIO7、BCLK=GPIO15、LRC=GPIO16 |
| 左眼屏 | GC9A01 1.28" 240×240：SCL=21、SDA=47、DC=40、RES=45（CS/BL 不接，BL→3V3） |
| 右眼屏 | GC9A01 1.28" 240×240：SCL=41、SDA=42、DC=38、RES=39（CS/BL 不接，BL→3V3） |
| 按键 | BOOT（GPIO0）：短按=开始/打断，启动中未联网=重置配网 |
| 触摸（v2） | 4 路电容触摸：TP4=GPIO1、TP3=GPIO2、TP2=GPIO13、TP1=GPIO14（各串 1kΩ） |

双屏各占一个 SPI 主机（SPI2_HOST / SPI3_HOST），20 MHz、mode 0、BGR、颜色反转开、X 镜像开。

## 目录

```
boards/esp32s3-a-dualeye/
  config.h                 板级引脚与显示参数
  esp32s3-a-dualeye.cc     双屏 + 音频 + 按键初始化
  sdkconfig.defaults.board 该板型的 Kconfig 默认值
patches/
  0001-esp32s3-a-dualeye-board.patch   对 AI_EYE 上游的框架改动（6 个文件）
firmware/
  a-dualeye-v1.bin         基础版（无触摸）
  a-dualeye-v2-touch.bin   带 4 路触摸
```

## 从零编译（约 2 小时 / 2 核）

```bash
git clone --depth 1 https://github.com/SmartArduino/RoPet_ESPS3_AI_EYE.git ai_eye
cd ai_eye
git apply /path/to/patches/0001-esp32s3-a-dualeye-board.patch
cp -r /path/to/boards/esp32s3-a-dualeye main/boards/

export IDF_PATH=<你的 esp-idf 5.4.x 路径>
source $IDF_PATH/export.sh

idf.py -DIDF_TARGET=esp32s3 \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32s3;main/boards/esp32s3-a-dualeye/sdkconfig.defaults.board" \
  build
```

必须用 **ESP-IDF 5.4.x**（上游 `idf_component.yml` 要求 `idf >= 5.4`；用 IDF 6.x 会因 `mqtt`/`cjson` 组件移除而编译失败，需要额外打兼容补丁）。

## 烧写

整包已合并，**只烧 0x0 一个文件**：

```bash
esptool --chip esp32s3 -p COMx write_flash 0x0 firmware/a-dualeye-v2-touch.bin
```

包内分段（供 Flash DownloadTool 分开烧时参考）：

| 地址 | 内容 |
|---|---|
| 0x0 | bootloader |
| 0x8000 | partition-table（16MB 布局） |
| 0xd000 | ota_data_initial |
| 0x10000 | srmodels.bin（esp-sr 唤醒词模型，漏了会"能开机但喊不醒"） |
| 0x100000 | xiaozhi.bin（应用） |

重新合片的命令：

```bash
esptool --chip esp32s3 merge_bin -o full.bin \
  --flash_mode dio --flash_freq 40m --flash_size 16MB \
  0x0 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0xd000 build/ota_data_initial.bin \
  0x10000 build/srmodels/srmodels.bin \
  0x100000 build/xiaozhi.bin
```

## 已验证 / 未实现

- 已验证：编译通过、整包生成、情绪标签驱动的眼眶映射表（21 种）存在、双屏初始化日志入包。
- 未实现：待机时钟/日期界面、收音机、频谱仪；摄像头。4 路触摸仅 v2 版本启用。
