# Guided Dart 编译、烧录与发布入口

本文件覆盖 App 固件构建、烧录、LoRa 模块配置、Windows 上位机打包和发布前自检。除特别说明外，命令均在仓库根目录的 PowerShell 中执行。

固件已移除 Bootloader 和无线 OTA，App 直接链接并运行在内部 Flash 起始地址 `0x08000000`；升级或调试均烧录普通 App BIN 或 ELF。`build_all.ps1` 只编译、运行离线测试并校验镜像，不会烧录主控，也不会打包上位机。

## 1. 编译 App

需要 PowerShell、CMake、Ninja、`arm-none-eabi-gcc` 和 Python。未从 PATH 检测到工具链时，可通过 `-Toolchain` 指定：

```powershell
.\build_all.ps1 -Configuration Release

# 或显式指定编译器
.\build_all.ps1 -Toolchain "C:\path\to\arm-none-eabi-gcc.exe"
```

脚本采用带 BOM 的 UTF-8 编码，可在 Windows PowerShell 5.1 和 PowerShell 7 中运行。产物统一位于 `out\firmware`：

```text
Guided_dart_app.bin    App 原始镜像，可直接烧录到 0x08000000
Guided_dart_app.elf    App 调试镜像，装载地址 0x08000000
```

`out\build\app` 下保留 CMake 构建的 `Guided_dart_2027.bin/.elf`，与上述产物等价。仓库根目录包含完整 App 源码，提交时须同时保留 `Core/`、`component/`、`.ioc` 和链接脚本。

## 2. 烧录 App

确认 ST-Link 已连接后执行：

```powershell
# 烧录 out\firmware\Guided_dart_app.bin
.\tools\flash_swd.ps1

# 或显式指定 BIN 镜像
.\tools\flash_swd.ps1 -Image out\firmware\Guided_dart_app.bin
```

脚本会校验镜像大小、App 向量表和入口地址，再通过 OpenOCD 写入 `0x08000000` 并校验、复位。默认使用 `interface/stlink.cfg` 和 `target/stm32g4x.cfg`。使用 CMSIS-DAP/DAPLink 读取或烧录带日志功能的固件时，见 [docs/DAP_FLIGHT_LOG.md](docs/DAP_FLIGHT_LOG.md)。

开始前可运行一次工程检查：

```powershell
.\tools\doctor.ps1 -Port <COM口>
```

## 3. 配置 LoRa 模块

电脑端 EWM32M：

```powershell
python .\tools\guided_dart_tool.py probe-lora <COM口> --profile ewm32 --local-baud 9600
python .\tools\guided_dart_tool.py configure-lora <COM口> --profile ewm32 --address 0 --channel 23 --air-rate 5 --uart-baud 115200
```

主控端 EWM220M-400T22S（配置模式 UART 固定 9600）：

```powershell
python .\tools\guided_dart_tool.py probe-lora <COM口> --profile ewm220
python .\tools\guided_dart_tool.py configure-lora <COM口> --profile ewm220 --uart-baud 115200 --air-rate 5 --channel 23
```

配置前把待配置模块的 M0、M1 同时拉高，完成后恢复 M0=M1=0 并重新上电。信道 23 对应 433.125 MHz，`air-rate 5` 为 19.2 kbps。EWM32 和 EWM220 使用不同配置帧；工具和上位机共用根目录的 `lora_profiles.py`。

主控端模块没有引出 M0/M1 时，不能通过 SWD 读取其内部射频寄存器；SWD 只能确认 STM32 的 USART1、DMA 和收发缓存。此时电脑端只能按主控模块的已知参数配置，不能反推出未知信道。

## 4. 打包 Windows 上位机

仓库根目录的 `GuidedDartGroundStation.exe` 是已打包的单文件发布产物，可直接运行。源码位于 `groundstation/`，重新打包步骤：

```powershell
python -m pip install -r .\groundstation\requirements.txt
.\groundstation\build_windows.ps1
```

脚本会生成 `out\groundstation\GuidedDartGroundStation.exe`。如需更新仓库根目录的发布版，将新生成的 EXE 复制到根目录即可。该 EXE 已包含 `lora_profiles.py` 等 Python 模块，运行时不需要旁边的 `.py` 文件，也不要求目标电脑安装 Python。

## 5. 测试与发布前自检

`build_all.ps1` 已包含主机协议测试和可用的 C 日志测试。也可以单独执行：

```powershell
python .\tools\test_protocol.py
python .\tools\test_lora_profiles.py
python .\tools\test_attitude_policy.py
```

修改 `component/imu_log.c` 或日志记录格式后，还需重新编译并运行 C 主机测试。新增文件后应确认没有被 `.gitignore` 误忽略；`out/`、`build/` 和 `__pycache__/` 等生成目录不应提交。

## 硬件约定

```text
LoRa：PA9/PA10 -> USART1，115200 8N1
视觉：USART2，921600
IMU：SPI1，PA5/PA6/PA7
外挂 W25Q128：SPI2，PB12 CS、PB13 SCK、PB14 MISO、PB15 MOSI
电脑端 LoRa：使用系统实际枚举的串口，上位机启动后从端口列表选择
```

不要在源码目录单独创建 CMake 构建目录；统一使用仓库根目录的 `out`。
