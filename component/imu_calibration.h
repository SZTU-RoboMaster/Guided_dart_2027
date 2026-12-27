#ifndef IMU_CALIBRATION_H__
#define IMU_CALIBRATION_H__

#include <stdbool.h>

/* 从外挂 Flash 恢复已经保存的陀螺零偏。 */
bool imu_calibration_load(void);

/* 执行一次静止校准并保存，调用期间设备必须保持静止。 */
bool imu_calibration_run_and_save(void);

#endif /* IMU_CALIBRATION_H__ */
