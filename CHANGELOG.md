# 修改说明

## 2026-12-30：上电 IMU 校准改为失败无限重试

### 问题

上电静止校准一次失败后，`dart_control_init()` 会返回 `DART_ERR_IMU_CALIBRATION`，
控制状态停在 `PHASE_IDLE(0)`，只能重新上电。冷启动时舵机启动扰动或短时间未静止
都可能触发该保护，导致设备无法进入待发射状态。

### 修改

- 新增 `imu_calibrate_gyro_bias_wait()`：反复调用原有的静止校准，失败后重新等待、
  采样，不设置总时限，直到校准成功才返回。
- `dart_control_init()` 改为调用该上电等待函数；校准期间保持四路舵机 15° 启动偏转，
  成功后继续姿态初始化、自动进入 `PHASE_ARMED`、舵机回中并启动控制周期。
- 保留 `imu_calibrate_gyro_bias()` 的 5 秒限时版本，只供上位机手动陀螺校准使用，
  避免 LoRa 命令处理期间无限占用主循环；上电路径不受这个限时影响。
- 更新 `ARCHITECTURE.md` 中的上电校准失败处理说明。

### 验证

- 使用工程缓存的 ARM GCC 工具链重新构建成功：
  - FLASH：120168 / 131072 字节
  - RAM：21704 / 32768 字节
  - `build/Guided_dart_2027.bin`：120168 字节
  - BIN SHA256：`E071DDC2543852CE7DF3CAF5D810DF1079006E7D4B49B3A4617CB5920D345D46`
- 本次只验证了编译和链接，未进行实机静止校准或飞行验证。

### 涉及文件

- `component/imu.h`
- `component/imu.c`
- `component/dart_control.c`
- `ARCHITECTURE.md`
- `CHANGELOG.md`

## 2026-12-30：调整 OpenMV 相机成像方向与录像设置

- 将 `RECORD_MODE` 从 `"auto"` 改为 `"off"`，默认不在飞行时录制 MJPEG 视频，
  以减少编码开销并避免录制影响视觉处理帧率。
- 在传感器初始化时启用水平镜像和垂直翻转，使相机安装方向与目标图像坐标约定一致。
- 补充相机方向设置的注释；需要回看视频时可将 `RECORD_MODE` 再切回 `"auto"` 或
  `"always"`，但应在 OSD 或串口日志中确认帧率仍满足要求。
- 本次只调整 OpenMV 端设置，未修改与其通信的 STM32 协议和上位机代码。
- 涉及文件：`openmv_vision_guidance_2027.py`。

## 2026-12-30：恢复上电 IMU 静止校准

本节记录第一次提交 `aa95a42` 时的行为；其中上电校准失败后返回空闲的处理已由最上方
“上电 IMU 校准改为失败无限重试”一节更新。

### 问题

`dart_control_init()` 此前只尝试读取外挂 Flash 中保存过的陀螺零偏，随后直接进入
`PHASE_ARMED`。如果没有校准记录，或者记录来自之前的安装状态，固件仍可能在无有效
零偏补偿的情况下启动并进入待发射状态。这也与 `ARCHITECTURE.md` 中描述的“上电先完成
IMU 静止校准，再回中并允许控制周期运行”不一致。

### 修改

- 在 `imu_init()` 确认 IMU 可用后、初始化 AHRS 和进入 `PHASE_ARMED` 前，调用
  `imu_calibrate_gyro_bias()` 重新进行上电静止校准。
- 校准成功后继续原有流程：初始化控制模块、进入 `PHASE_ARMED`、回中并启动控制周期。
- 校准失败时将 `ready` 设为 `false`，状态设为 `DART_ERR_IMU_CALIBRATION`，立即返回；
  此时不启动控制周期、不进入待发射状态，四路舵机保持 15° 启动偏转，需保持静止后重新上电。
- 保留上位机手动陀螺校准和写入外挂 Flash 的功能；上电时会重新校准，不再直接使用旧记录。
- 更新相关源码注释，说明新的上电校准和失败处理流程。

### 上电时序

1. `servo_init()` 将四路舵机置为 15° 启动偏转。
2. 初始化 IMU；传感器不可用时保持未就绪并返回 `DART_ERR_IMU_READ`。
3. 进行陀螺零偏静止校准：先等待约 1 秒，再采集 2000 个样本并检查各轴角速度峰峰值，
   总超时为 5 秒；本步骤会阻塞主初始化流程。
4. 校准成功后才执行姿态初始化、自动进入 `PHASE_ARMED`、舵机回中并设置 `ready = true`。

由于 LoRa 服务在上电初始化结束后才开始遥测，上位机首次看到状态时通常已经是
`PHASE_ARMED(1)`，但在此之前固件已经完成静止校准。当前自动武装策略本次未改动。

### 验证

- 使用工程缓存的 ARM GCC 工具链重新构建成功：
  - FLASH：120172 / 131072 字节
  - RAM：21704 / 32768 字节
  - `build/Guided_dart_2027.bin`：120172 字节
  - BIN SHA256：`FCAEA3DA134E9A781CC9AAD9AB5C61DE72557AF2F0EC8BEDC82335947ED85475`
- 本次只验证了编译和链接，未进行实机静止校准或飞行验证。

### 涉及文件

- `component/dart_control.c`
- `component/lora_param.c`
- `CHANGELOG.md`
