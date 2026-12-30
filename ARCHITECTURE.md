# Guided Dart 工程架构

## 顶层目录

```text
Guided_dart_2027/
├─ Core/                STM32G431 App 的启动、外设初始化和中断
├─ Drivers/             STM32 HAL、CMSIS 和芯片厂商代码
├─ Middlewares/         USB CDC 等中间件
├─ USB_Device/          USB CDC 设备代码
├─ component/           App 业务代码
├─ groundstation/       Windows 上位机源码和打包脚本
├─ tools/               镜像校验、模块配置、烧录和自检工具
├─ docs/                测试、DAP 日志和开发文档
└─ out/                 正式构建与打包输出目录，不提交到 Git
```

根目录的 `build_all.ps1` 负责 App 构建和离线测试，`groundstation/build_windows.ps1` 负责上位机打包。根目录的 `GuidedDartGroundStation.exe` 是当前发布用的单文件上位机。

## App 业务分层

```text
Core/Src/main.c
    ↓
component/app_runtime.c       启动顺序和主循环服务编排
    ├─ lora_service.c          LoRa 接收和协议帧分发
    │   ├─ lora_protocol.c     帧格式和 CRC16
    │   └─ lora_param.c        设备信息、参数读写和 ACK
    ├─ external_flash.c        W25Q128 SPI2 驱动
    ├─ imu_log.c               200 Hz 原始 IMU 日志、批量写入和分块读取
    ├─ flight_log_dap.c        DAPLink 读取日志用的 SRAM 邮箱和窗口服务
    └─ dart_control.c          200 Hz 飞控控制链路
        ├─ imu / ahrs
        ├─ flight_state
        ├─ guidance
        ├─ rate_control
        ├─ control_allocation
        └─ servo
```

`app_runtime.c` 是 App 唯一的服务编排入口；驱动和业务模块不反向调用主循环。CubeMX 生成文件只负责硬件初始化，中断回调通过明确的模块接口转发。可选的强化学习制导组件位于 `component/rl_guidance_policy.c`、`component/rl_guidance_proxy_adapter.c` 和 `component/rl_guidance_proxy_policy.c`，通过制导策略接口接入。

## 飞控与视觉链路

1. OpenMV 在 RGB565 图像中检测绿色目标，结合形状、历史轨迹和多帧时间窗口筛选观测，并输出目标位置、像素速度、尺寸、置信度、距离字段和采集时间戳。时间融合会按像素速度将窗口内样本对齐到当前时刻，因此输出不只是单帧原始测量。
2. STM32 接收并校验 V5/CRC16 数据帧，结合目标置信度和帧龄驱动飞行状态机。制导计算将像素位置换算为视线角，进行滚转补偿、陀螺转动补偿、视线滤波和执行延迟预测。
3. 新的有效视觉帧到达时，制导外环生成滚转、俯仰和偏航角速度指令；当前 APN 分支还加入视线角加速度处理和 IMU 估计的速度方向偏角反馈。
4. IMU 角速度控制器以 200 Hz 跟踪角速度指令，并提供角加速度阻尼。自稳/捕获阶段的控制与视觉制导阶段不同：当前自稳/捕获阶段会将俯仰力矩置零。
5. 加权正则化伪逆根据 3×4 舵效矩阵、动压估计和固定控制轴误差权重计算四路舵偏，随后分别应用位置及速率限幅；限幅后不进行饱和重分配。

视觉制导与短时保持阶段在进入角速度内环前，对基础 `q_cmd/r_cmd` 分别施加连续反比增益：`g_axis = min(T_ref_axis / max(t_go, DART_GUIDANCE_TGO_MIN_S), G_max_axis)`。俯仰使用 `DART_GUIDANCE_TGO_PITCH_REFERENCE_S/PITCH_GAIN_MAX`，偏航使用 `DART_GUIDANCE_TGO_YAW_REFERENCE_S/YAW_GAIN_MAX`，两轴可独立整定。`T_go` 估计、模型兜底和丢帧保持统一限制在 `DART_GUIDANCE_TGO_EST_MIN_S` 到 `DART_GUIDANCE_TGO_EST_MAX_S`；`DART_GUIDANCE_NEAR_TGO_S` 只在捕获项衰减开启时使用，不再限制 `T_go`。最终指令仍受角速度限幅，力矩和舵面限幅继续生效。原来的四档分配权重调度已删除，固定权重由 `DART_CA_*_WEIGHT` 配置；滚转、自稳/捕获和失效保护指令不使用此反比增益。保持历史只保存基础指令，避免相邻周期反复累乘。

飞行状态机包含待发射、发射确认与屏蔽、自稳、目标捕获、视觉制导、短时丢失保持、失效保护和飞行结束阶段。TIM2 中断只置位 200 Hz 周期标志，控制计算在主循环调用的 `dart_control_process()` 中完成。

视觉短时丢失处理由 `DART_GUIDANCE_COAST_MODE` 选择：`0` 保留原有的末条角速度指令保持与衰减；`1` 按 LOS 角/角速度和当前机体角速度逐周期预测相对视线，并根据失联时长及配置的不确定度界限衰减指令。预测时限、最大控制周期间隔和误差增长界限集中在 `dart_config.h`。超出预测条件后，预测模式输出零俯仰/偏航角速度指令，角速度内环提供阻尼，滚转保持仍继续。

上电后四路舵机先保持 `DART_SERVO_STARTUP_DELTA` 配置的偏转，STM32 完成 IMU 静止校准、姿态预热、控制模块和视觉串口初始化，并成功启动控制定时器后回中。该动作表示本地初始化完成，不等待 OpenMV 首帧或目标锁定。上电静止校准失败时会保持启动偏转并无限重试，直到机体静止、校准通过后才进入待发射状态；控制定时器启动失败时同样保留启动偏转，控制循环不进入就绪状态。

### 关键配置与实现入口

- `component/dart_config.h`：相机、IMU 安装方向、控制增益、舵机和舵效矩阵等集中参数。
- `component/dart_control.c`：200 Hz 姿态估计、状态机和主控制流程。
- `component/guidance.c`：视线角/视线角速度制导、滚转解耦和延迟补偿。
- `component/rate_control.c`：IMU 角速度内环。
- `component/control_allocation.c`：三轴控制量到四个舵面的控制分配。
- `component/vision_link.c`：带 CRC16 校验的 V5 视觉串口协议解析器。
- `component/vision_protocol.h`：V5 视觉帧字段、长度和有效标志定义。
- `component/imu_log.c`、`component/external_flash.c`、`component/flight_log_dap.c`：原始日志采集、外挂 Flash 存储和 DAPLink 读取。
- `openmv_vision_guidance_2027.py`：与 STM32 V5 协议配套的 OpenMV 彩色视觉程序。

## OpenMV 视觉端

使用 OpenMV IDE 打开并运行 `openmv_vision_guidance_2027.py`。完成台架验证后，可将其保存为相机上的 `main.py`，使其上电自动运行。视觉端执行候选关联和多帧时间融合；STM32 对融合后的观测计算视线量，并进行滚转/陀螺补偿、滤波及延迟预测。

为保证视觉帧率，默认设置如下：

- 图像分辨率为 QVGA RGB565。
- 串口波特率为 921600。
- OSD 叠加默认开启，可显示帧率、目标跟踪状态、置信度和距离信息。
- MJPEG 录像关闭。
- STM32 根据帧龄、相机处理延迟和舵机延迟预测视线状态。

当前脚本将 `DISTANCE_CALIBRATED` 设为 `True`，并使用 `DIST_A=26000`、`DIST_B=0` 计算距离。目标半径小于 2 px 或距离滤波不可用时，脚本发送 `DIST_UNAVAILABLE_DM=0`；这与 V5 协议一致，STM32 会转而使用光学或速度模型估算 `t_go`。

`USART2` 已配置为 921600 baud，RX/TX DMA 均为 Normal 模式；视觉帧通过 USART2 RX DMA 接收。使用 CubeMX 重新生成代码时，需要保留这些设置，否则视觉接收逻辑可能无法正常工作。

## 上位机分层

- `groundstation/protocol.py`：帧、CRC、参数消息、ZUPT 和连续时间 B 样条轨迹优化。
- `groundstation/main.py`：Tk UI、串口线程、队列和页面事件。
- `groundstation/dap_link.py`、`groundstation/dap_flight_log.py`、`groundstation/dap_flight_panel.py`：DAPLink 连接、日志读取协议和读取界面。
- `lora_profiles.py`：EWM220 配置寄存器模型和项目默认参数；EWM32 使用固定命令帧。
- `tools/guided_dart_tool.py`：无界面镜像校验和模块配置命令。
- `groundstation/build_windows.ps1`：PyInstaller 单文件打包。

上位机串口读取线程只负责解析和入队，UI 线程只负责消费队列和更新控件。

轨迹处理分为实时观测和离线拟合两层：实时层保留遥测样本，离线层在用户点击拟合后运行 ZUPT 或连续时间 B 样条。带 `0x10` 速度方向字段时，三轴投影优先使用固件弹道方向；B 样条同时保留速度积分位移基线，避免平滑项压缩恒速段距离。原始 IMU 日志由 `imu_log.c` 在控制周期复制到 RAM，再由主循环批量写入外挂 Flash；回传使用独立日志消息和偏移重试。

## 规范约定

- 新增业务代码放入 `component/` 或 `groundstation/`，不把业务逻辑写进 CubeMX 生成驱动。
- 所有新注释使用简体中文；厂商代码和历史注释不批量改写。
- App BIN 和 ELF 均链接在内部 Flash 起始地址 `0x08000000`，通过 ST-Link/SWD 或调试器直接烧录。
- 构建与打包产物统一输出到 `out/`，不提交到 Git。
- LoRa 工程默认信道 23、空口速率编号 5（19.2 kbps）、数据 UART 115200，配置 UART 9600。
- 上位机将飞行阶段枚举映射为中文：待机、已武装、发射、稳定、目标捕获、制导、滑翔、失效保护、结束。
- 修改协议字段时必须同步修改 C 端、Python 端和 `tools/test_protocol.py`。
