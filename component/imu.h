/**
 * @file    imu.h
 * @brief   IMU 驱动 — ICM-45686（SPI1，模式 3，PA4 片选）
 *
 *          参考: Guided_DartV1.0/component/imu.c
 *          芯片: ICM-45686, WHO_AM_I = 0xE9
 *          陀螺: ±2000dps, ODR 1600Hz
 *          加计: ±16g, ODR 1600Hz
 */

#ifndef IMU_H__
#define IMU_H__

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float gx, gy, gz;      /* 陀螺角速度 (rad/s) */
    float ax, ay, az;      /* 加速度 (m/s^2) */
    float temp_c;          /* 温度 (°C) */
    bool  data_ready;      /* 数据有效 */
    /* 芯片坐标系、未校准和未滤波的寄存器值；顺序为加速度、陀螺、温度。 */
    int16_t raw_sensor[7];
    uint32_t sample_timestamp_ms; /* 发起本次寄存器读取的主控时刻，分辨率 1 ms */
} imu_data_t;

void imu_init(void);
/* 返回传感器自检是否通过；失败时允许通信服务继续运行。 */
bool imu_is_available(void);
bool imu_read(imu_data_t *out);
/* 静止检测与零偏校准通过时返回 true，重试耗尽返回 false。 */
bool imu_calibrate_gyro_bias(void);
/* 上电初始化使用：失败后重新等待并采样，直到校准成功才返回。 */
void imu_calibrate_gyro_bias_wait(void);
void imu_get_gyro_bias(float *bx, float *by, float *bz);
void imu_set_gyro_bias(float bx, float by, float bz);
bool imu_gyro_bias_valid(void);

#endif /* IMU_H__ */
