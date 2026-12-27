# Guided Dart 工程总入口

当前工程由 App、Bootloader、LoRa 协议、Windows 上位机和工具链组成。

完整构建、接线、首次烧录和测试步骤见 [BUILD_GUIDE.md](BUILD_GUIDE.md)。

当前 LoRa 优先的统一操作说明见 [LOOP_GUIDE.md](LOOP_GUIDE.md)。

目录职责和模块边界见 [ARCHITECTURE.md](ARCHITECTURE.md)，OTA 升级操作与完整状态流程见 [docs/OTA_UPGRADE_FULL_FLOW.md](docs/OTA_UPGRADE_FULL_FLOW.md)，协议设计和故障处理见 [docs/OTA_DESIGN.md](docs/OTA_DESIGN.md)。

## 常用构建与烧录命令

```powershell
cd D:\JetBrains\CLionworkspace\Guided_dart_2027
.\build_all.ps1 -Configuration Release -Version 1
.\tools\flash_swd.ps1 -Mode All
```

输出统一放在 `out\`：

```text
out\build\app\                 App 构建目录
out\build\bootloader\          Bootloader 构建目录
out\firmware\Guided_dart_bootloader.bin/.elf
out\firmware\Guided_dart_app.bin/.elf
out\firmware\Guided_dart_app_swd.bin
out\firmware\Guided_dart_initial_full.bin/.elf
```

Boot、App、Boot+App 和合并整片的烧录命令见 [BUILD_GUIDE.md](BUILD_GUIDE.md)。本固件构建入口不打包上位机。

当前仍保持 Bootloader 16KB、App 110KB、元数据 2KB 的内部布局；外挂 W25Q128 已提供 A/B 镜像槽，Bootloader 先写外部备用槽，校验通过后再替换内部 App。

## 飞行控制与制导流程

1. OpenMV 在 RGB565 图像中检测绿色目标，结合形状、历史轨迹和多帧时间窗口筛选观测，并输出目标位置、像素速度、尺寸、置信度、距离字段和采集时间戳。时间融合会按像素速度将窗口内样本对齐到当前时刻，因此输出不只是单帧原始测量。
2. STM32 接收并校验 V5/CRC16 数据帧，结合目标置信度和帧龄驱动飞行状态机。制导计算将像素位置换算为视线角，进行滚转补偿、陀螺转动补偿、视线滤波和执行延迟预测。
3. 新的有效视觉帧到达时，制导外环生成滚转、俯仰和偏航角速度指令；当前 APN 分支还加入视线角加速度处理和 IMU 估计的速度方向偏角反馈。
4. IMU 角速度控制器以 200 Hz 跟踪角速度指令，并提供角加速度阻尼。自稳/捕获阶段的控制与视觉制导阶段不同：当前自稳/捕获阶段会将俯仰力矩置零。
5. 加权正则化伪逆根据 3×4 舵效矩阵、动压估计和固定控制轴误差权重计算四路舵偏，随后分别应用位置及速率限幅；限幅后不进行饱和重分配。

视觉制导与短时保持阶段在进入角速度内环前，对基础 `q_cmd/r_cmd` 分别施加连续反比增益：`g_axis = min(T_ref_axis / max(t_go, DART_GUIDANCE_TGO_MIN_S), G_max_axis)`。俯仰使用 `DART_GUIDANCE_TGO_PITCH_REFERENCE_S/PITCH_GAIN_MAX`，偏航使用 `DART_GUIDANCE_TGO_YAW_REFERENCE_S/YAW_GAIN_MAX`，两轴可独立整定。`T_go` 估计、模型兜底和丢帧保持统一限制在 `DART_GUIDANCE_TGO_EST_MIN_S` 到 `DART_GUIDANCE_TGO_EST_MAX_S`；`DART_GUIDANCE_NEAR_TGO_S` 只在捕获项衰减开启时使用，不再限制 `T_go`。最终指令仍受角速度限幅，力矩和舵面限幅继续生效。原来的四档分配权重调度已删除，固定权重由 `DART_CA_*_WEIGHT` 配置；滚转、自稳/捕获和失效保护指令不使用此反比增益。保持历史只保存基础指令，避免相邻周期反复累乘。

飞行状态机包含待发射、发射确认与屏蔽、自稳、目标捕获、视觉制导、短时丢失保持、失效保护和飞行结束阶段。TIM2 中断只置位 200 Hz 周期标志，控制计算在主循环调用的 `dart_control_process()` 中完成。

视觉短时丢失处理由 `DART_GUIDANCE_COAST_MODE` 选择：`0` 保留原有的末条角速度指令保持与衰减；`1` 按 LOS 角/角速度和当前机体角速度逐周期预测相对视线，并根据失联时长及配置的不确定度界限衰减指令。预测时限、最大控制周期间隔和误差增长界限集中在 `dart_config.h`。超出预测条件后，预测模式输出零俯仰/偏航角速度指令，角速度内环提供阻尼，滚转保持仍继续。

上电后四路舵机先保持 `DART_SERVO_STARTUP_DELTA` 配置的偏转，STM32 完成 IMU 静止校准、姿态预热、控制模块和视觉串口初始化，并成功启动控制定时器后回中。该动作表示本地初始化完成，不等待 OpenMV 首帧或目标锁定。校准重试耗尽或控制定时器启动失败时保留启动偏转，控制循环不进入就绪状态；保持机体静止后重新上电校准。

## 重要文件

- `component/dart_config.h`：相机、IMU安装方向、控制增益、舵机和舵效矩阵等集中参数。
- `component/dart_control.c`：200 Hz 姿态估计、状态机和主控制流程。
- `component/guidance.c`：视线角/视线角速度制导、滚转解耦和延迟补偿。
- `component/rate_control.c`：IMU角速度内环。
- `component/control_allocation.c`：三轴控制量到四个舵面的控制分配。
- `component/vision_link.c`：带 CRC16 校验的 V5 视觉串口协议解析器。
- `component/vision_protocol.h`：V5 视觉帧字段、长度和有效标志定义。
- `openmv_vision_guidance_2027.py`：与 STM32 V5 协议配套的 OpenMV 彩色视觉程序。
- `docs/testing/`：按优先级整理的参数标定、台架调试、飞行验证和记录模板。

当前工程中的 USART2 已配置为 921600 baud，RX/TX DMA 均为 Normal 模式；视觉帧通过 USART2 RX DMA 接收。使用 CubeMX 重新生成代码时，需要保留这些设置，否则视觉接收逻辑可能无法正常工作。

## OpenMV 使用方法

使用 OpenMV IDE 打开并运行 `openmv_vision_guidance_2027.py`。完成台架验证后，可将其保存为相机上的 `main.py`，使其上电自动运行。视觉端执行候选关联和多帧时间融合；STM32 对融合后的观测计算视线量，并进行滚转/陀螺补偿、滤波及延迟预测。

为保证视觉帧率，默认设置如下：

- 图像分辨率为 QVGA RGB565。
- 串口波特率为 921600。
- OSD 叠加默认开启，可显示帧率、目标跟踪状态、置信度和距离信息。
- MJPEG录像关闭。
- STM32 根据帧龄、相机处理延迟和舵机延迟预测视线状态。

当前脚本将 `DISTANCE_CALIBRATED` 设为 `True`，并使用 `DIST_A=26000`、`DIST_B=0` 计算距离。目标半径小于 2 px 或距离滤波不可用时，脚本发送 `DIST_UNAVAILABLE_DM=0`；这与 V5 协议一致，STM32 会转而使用光学或速度模型估算 `t_go`。

## 首次上机前必须完成的标定

默认参数只能作为工程起点，不能直接视为正确的实机参数。至少需要依次确认：

1. IMU 三轴与机体滚转、俯仰、偏航方向一致。
2. 四路舵机中位、行程和正负方向正确。
3. 舵效矩阵中每个舵面对三轴力矩的符号正确。
4. 相机焦距、主点和相机安装偏角已经标定。
5. 目标位于画面不同方向时，制导指令方向正确。
6. 角速度内环稳定后，再逐步增加视觉外环增益。
7. 实测并填写图像处理延迟和舵机响应延迟。

详细顺序见 `docs/testing/README.md`。其中 `01_PARAMETER_CALIBRATION.md` 明确区分了必须实测、闭环调参、现场调参和通常固定的参数。

## 安全说明

本工程是可编译的工程基线，并不是已经完成实机验证的飞行控制器。仅凭代码无法确定相机内参、IMU安装符号、舵机方向、连杆几何和实际气动舵效。

首次测试应使用软质训练头、刚性约束装置、可靠捕获网和封闭测试区域。应先完成无桨叶/无舵角、受约束小舵量和低能量测试，再逐步扩大控制权限；不要使用默认参数直接进行无约束发射。
