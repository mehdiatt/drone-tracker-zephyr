/*
 * IMU thread: MPU6050 acquisition at 50 Hz, gyroscope calibration,
 * attitude estimation (roll, pitch, yaw) and publishing to telemetry.
 */

#ifndef IMU_H
#define IMU_H

#include <zephyr/device.h>

/* Sampling period: 20 ms = 50 Hz (NM1 suggests 20 to 50 Hz) */
#define IMU_PERIOD_MS 20

/*
 * Starts the IMU thread. The MPU6050 must already have been initialised
 * with mpu6050_init(). Returns 0 on success.
 */
int imu_start(const struct device *i2c);

#endif /* IMU_H */
