# Guided Dart 编译与烧录入口

本文件只维护普通 App 固件编译和 ST-Link 烧录命令；上位机打包不属于本入口。

仓库根目录包含完整 App 源码，提交时须同时保留 `Core/`、`component/`、`.ioc` 和链接脚本。固件已不再包含 Bootloader，App 直接链接并运行在内部 Flash 起始地址 `0x08000000`。

若编译提示 `version control conflict marker in file`，应先完成 Git 合并或 rebase，清除源码中的冲突标记再编译。由此引发的类型未定义和宏重复定义会随冲突解决一并消失。

## 编译命令

```powershell
cd D:\cj\Documents\GitHub\Guided_dart_2027
.\build_all.ps1 -Configuration Release
```

构建与烧录脚本均采用带 BOM 的 UTF-8 编码，可直接在 Windows PowerShell 5.1 或 PowerShell 7 中运行。`build_all.ps1` 只生成并校验固件，不会烧录主控；烧录需另行执行下方命令。

产物统一位于 `out\firmware`：

```text
Guided_dart_app.bin    App 原始镜像，可直接烧录到 0x08000000
Guided_dart_app.elf    App 调试镜像，装载地址 0x08000000
```

`out\build\app` 下还保留 CMake 构建的 `Guided_dart_2027.bin/.elf`，与上述产物等价。

## 烧录命令

确认 ST-Link 已连接后执行：

```powershell
# 烧录默认 App 镜像
.\tools\flash_swd.ps1

# 或显式指定 BIN 镜像
.\tools\flash_swd.ps1 -Image out\firmware\Guided_dart_app.bin
```

脚本会校验镜像大小、App 向量表和入口地址，随后通过 OpenOCD 将 BIN 写入 `0x08000000` 并执行校验和复位。需要调试时，OpenOCD 使用 `interface/stlink.cfg` 与 `target/stm32g4x.cfg`。也可以在 VS Code 中直接烧录或调试链接在 `0x08000000` 的 `build\Guided_dart_2027.elf`。

## 硬件约定（保持不变）

```text
LoRa：PA9/PA10 -> USART1，115200 8N1
视觉：USART2，921600
IMU：SPI1，PA5/PA6/PA7
外挂 W25Q128：SPI2，PB12 CS、PB13 SCK、PB14 MISO、PB15 MOSI
电脑端 LoRa：使用系统实际枚举的串口，上位机启动后从端口列表选择
```

不要在源码目录单独创建 CMake 构建目录；统一使用仓库根目录的 `out`。
