# DAPLink 选择与完整飞行日志读取

本文记录无线 CMSIS-DAP（DAPLink）的选择、接线和完整日志读取流程。该流程通过
SWD 读取 STM32 内部 SRAM 中的日志邮箱，再由固件按窗口从外挂 W25Q128 取数据；
它不经过 LoRa，也不占用串口。

已用一套 Horco CMSIS-DAP V208 一主一从无线套装验证：烧录 ABI 1、128 字节记录的
固件后，记录 3 s、停止并提交，主机读取到 601 条、76928 字节的日志，CRC 全部通过，
并导出原始 BIN、CSV 和 JSON 元数据。

## 1. 探针怎么选

需要的是 **CMSIS-DAP/DAPLink SWD 调试探针**，且能被 pyOCD 识别为 CMSIS-DAP 探针。
本项目使用的是无线套装，购买时确认套装至少包含一个主机端和一个从机端；只有单个
USB 探针也可以，将它的 SWD 直接接到飞控即可。

- 可以选：标明 CMSIS-DAP、DAPLink，带 SWDIO、SWCLK、GND、3V3/VREF 的调试探针。
- 适合无线：一主一从、通过 DAPLink 无线链路连接的套装。主机 USB 接电脑，从机
  SWD 接飞控，两端都要供电并完成配对。
- 不要选：ST-Link、J-Link（它们不是 CMSIS-DAP），USB 转 TTL/FT232/CH340 串口线，
  以及只能当串口或 U 盘使用的 DAP 配件。本次日志读取不使用 UART TX/RX，也不使用
  SWO；只有 SWD 调试通道才读到 SRAM 邮箱。

把探针插到电脑后，可用下面的命令确认：

```powershell
..\Guided_dart_2027_sim\.venv\Scripts\python.exe -m pyocd list --probes
```

能列出 `CMSIS-DAP` 探针和 unique id 才符合要求。如果设备管理器中只新增了一个 COM
口，通常接错了协议或拿错了线。

## 2. SWD 接线

飞控这端按现有工程配置（`Guided_Dart.ioc`）使用 STM32G431 的 Serial Wire 引脚：

| DAPLink 从机/探针端 | 飞控板端 | 说明 |
| --- | --- | --- |
| SWDIO | PA13（SYS_JTMS-SWDIO） | 双向数据 |
| SWCLK | PA14（SYS_JTCK-SWCLK） | 时钟 |
| GND | GND | 必须共地 |
| 3V3 / VREF | 3.3V 参考电压 | 先看探针手册是输出还是参考，避免与板上 3.3V 电源对顶 |
| NRST（可选） | NRST | 连接异常时可用于复位连接；本次读日志和烧录没有依赖它 |

接线时看丝印，不要按杜邦线颜色猜。不要接 5V，不要把 SWD 接到 OpenMV 串口。若板上
已有独立电源，优先只接 GND、SWDIO、SWCLK 和 VREF（不要让两个 3.3V 输出互相供电）。
SWDIO、SWCLK 尽量用短线，松动接触是“识别到探针但读不到目标”的常见原因。

## 3. 无线主从配置

无线 DAPLink 会在电脑上出现一个名为 `D:` 的小容量 U 盘，里面有 `CONF.TXT`。一对
设备必须有匹配的地址，并分别设成主机端和从机端：

```ini
[base]
mode=master
addr=7b1ba1a2
[advance]
rate=2M
esp_down=enable
```

接电脑的一端设为 `mode=master`，接飞控的一端设为 `mode=slave`。修改保存后需要
重新给两端上电，两端都要上电；LED 状态说明见 Horco 说明书。当前这套设备的电脑端
配置已经确认是 `mode=master`，`addr=7b1ba1a2`、`rate=2M`、`esp_down=enable`，
与从机配套后即可使用。调试时曾短暂把电脑端切到 `mode=usb`，该改动没有断电生效，
也已经恢复成 `master`；无线一主一从场景不要用 `usb` 模式。

如果只是单个 USB 转 SWD 的探针，通常没有这个 U 盘配置，把探针 USB 插电脑、SWD
四线接飞控即可。

## 4. 固件构建和烧录

本功能所在的固件镜像包含 v4、128 字节的完整飞行日志格式和 SRAM 日志邮箱。旧固件
没有邮箱，主机连接后会在 SRAM 里扫描不到 `flight_log_dap`，必须先烧录新固件。

在 Windows 上用 pyOCD 经 CMSIS-DAP 烧录。STM32G431 的 flash 编程不能只指定通用的
`cortex_m` 目标，否则 pyOCD 可能显示成功却实际没有擦写任何页。要加载 ST 的器件包并
指定 `stm32g431cbux`：

```powershell
# 当前仓库已经下载了 Keil.STM32G4xx_DFP.2.2.0.pack 到 .tmp
..\Guided_dart_2027_sim\.venv\Scripts\python.exe -m pyocd flash `
  -u <探针 unique_id> `
  --pack .tmp\Keil.STM32G4xx_DFP.2.2.0.pack `
  -t stm32g431cbux -f 1m -M halt -e auto build\Guided_dart_2027.elf
```

如果用普通 USB CMSIS-DAP 探针且只需要有线方式，同样使用此命令；`-u` 可省略。
ST 器件包如果不存在，可从 `https://www.keil.com/pack/` 获取对应的
`Keil.STM32G4xx_DFP.2.2.0.pack`。烧录命令应看到
`Erased ... bytes ... programmed ... pages` 中页数非零，不能只看退出码。

## 5. 上位机读取流程

飞控上电后处于待发射状态；固件确认发射（进入 `LAUNCH` 阶段）的同一控制周期会
自动开始记录。若外挂 Flash 中已有已提交的完整日志，则在旧日志末尾继续追加，不会
清空旧场次；进入 `END` 阶段后自动停止并提交。下一次发射会从上次的结尾继续写，
直到 8 MiB 日志区（65504 条、约 327.5 秒）写满后，才按 4 KiB 扇区覆盖最旧的记录。
续写会保持日志时间轴单调：重启后若毫秒计数归零，`timestamp_ms` 会接在上一帧之后，
原始采样计数保留在 `sample_timestamp_ms`。固件会从旧日志头识别 32/64/128 字节记录，
其中旧版记录格式只读，导出后可用“手动开始新记录”重建为 128 字节完整格式。

启动 `groundstation` 上位机后，在“DAP 完整日志”页：

1. 点“刷新探针”，选中列出的其中一个 CMSIS-DAP 探针，点“连接”。
2. 连接只读 SRAM 邮箱；飞行结束并自动提交后，邮箱状态应为“已完整提交，可读取”。
3. 点“读取整段日志并导出”。读取在后台线程通过 2048 字节窗口完成，不会冻住其他
   串口页面。
4. 默认导出到 `groundstation/exports/`：原始 BIN（记录长度以邮箱报告为准，
   新记录为 128 字节）、UTF-8 CSV 和 JSON 元数据。界面预览只显示前 20 条，
   完整数据以 CSV 为准。
5. 需要释放日志区时，点“清空外挂 Flash 日志”。该操作只擦除外挂 Flash 的 8 MiB
   日志区（W25Q128 前半片），不会改动 `0x050000` 处的陀螺仪校准数据；确认后界面会
   显示清空进度，完成后记录数归零，可继续记录。清空期间不要断电或发射。

“手动开始新记录（会覆盖）”和“手动停止并提交”只用于不发射的地面测试。手动开始
同样会清空外挂 Flash 中上一段日志，执行前会弹窗确认；正常飞行不需要点这两个按钮。

## 6. 已验证结果

- 清空外挂 Flash 功能版固件构建：FLASH 120312/131072 B，RAM 21704/32768 B，
  `guided_dart_tool.py` 镜像校验通过；`test_imu_log` 与主机 Python 测试通过。该版本
  尚未烧录。
- 循环续写版固件构建：FLASH 119916/131072 B，RAM 21688/32768 B，`guided_dart_tool.py`
  镜像校验通过；`test_imu_log` 与主机 Python 测试通过。该版本尚未烧录。
- 已烧录到板上的仍是此前的自动开始/自动提交版（每次清空）；它在记录、重新连接和
  下载链路上做过端到端测试，但还没有完成实机发射触发验证。当前探针不在线，续写版
  待探针上线后再烧录验证。
- 烧录：使用 STM32G4 DFP 包和 `stm32g431cbux` 目标，擦除 48 扇区并编程 95 页。
- 无线读取：从机接飞控、主机接电脑，电脑端正常扫描到邮箱 `0x20004B7C`。
- 端到端测试：记录 3.0 s，601 条 × 128 字节；首条 `timestamp_ms=22803`，末条
  `timestamp_ms=25808`，全部记录解码通过，CSV 601 行、53 列。
- 旧记录兼容验证（2026-12-28）：探针 `Horco CMSIS-DAP v1`，邮箱 `0x20004B94`，
  记录长度 32 字节、代次 35、3699 条 / 118368 字节，200 Hz，时间跨度 18.49 s；
  整段读取 5.02 s，CRC 全部通过，BIN、CSV 和 JSON 导出成功。旧版 32 字节日志
  不含强化学习指令和舵面 PWM 等扩展字段。
- 主机测试：`tools/test_protocol.py`、`tools/test_lora_profiles.py`、
  `tools/test_attitude_policy.py` 全部通过。
