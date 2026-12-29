# Guided Dart 工程总入口

Guided Dart 是一套由 STM32G431 飞控、OpenMV 视觉、LoRa 数传和 Windows 上位机组成的制导镖工程。App 已移除 Bootloader，直接运行在内部 Flash 起始地址 `0x08000000`；外挂 W25Q128 用于保存原始 IMU 日志。

## 文档导航

| 文档 | 用途 |
| --- | --- |
| [BUILD_GUIDE.md](BUILD_GUIDE.md) | 固件编译、烧录、LoRa 配置、上位机打包和发布前自检 |
| [ARCHITECTURE.md](ARCHITECTURE.md) | 顶层目录、模块分层、飞控与视觉链路、关键参数入口 |
| [docs/DAP_FLIGHT_LOG.md](docs/DAP_FLIGHT_LOG.md) | 通过 CMSIS-DAP 读取完整飞行日志的选型、接线和操作步骤 |

## 快速开始

以下命令均在仓库根目录的 PowerShell 中执行：

```powershell
# 编译 App、运行主机测试并校验镜像（不烧录）
.\build_all.ps1 -Configuration Release

# 通过 ST-Link/OpenOCD 烧录 App
.\tools\flash_swd.ps1
```

编译和烧录的详细说明见 [BUILD_GUIDE.md](BUILD_GUIDE.md)。

仓库根目录的 `GuidedDartGroundStation.exe` 是单文件 Windows 上位机产物，可直接运行；源码位于 `groundstation/`。需要重新打包时执行：

```powershell
.\groundstation\build_windows.ps1
```

## 首次上机前必须完成的标定

默认参数只能作为工程起点，不能直接视为正确的实机参数。首次上机前至少需要依次确认：

1. IMU 三轴与机体滚转、俯仰、偏航方向一致。
2. 四路舵机中位、行程和正负方向正确。
3. 舵效矩阵中每个舵面对三轴力矩的符号正确。
4. 相机焦距、主点和相机安装偏角已经标定。
5. 目标位于画面不同方向时，制导指令方向正确。
6. 角速度内环稳定后，再逐步增加视觉外环增益。
7. 实测并填写图像处理延迟和舵机响应延迟。

## 安全说明

本工程是可编译的工程基线，并不是已经完成实机验证的飞行控制器。仅凭代码无法确定相机内参、IMU 安装符号、舵机方向、连杆几何和实际气动舵效。

首次测试应使用软质训练头、刚性约束装置、可靠捕获网和封闭测试区域。应先完成无舵角、受约束小舵量和低能量测试，再逐步扩大控制权限；不要使用默认参数直接进行无约束发射。
