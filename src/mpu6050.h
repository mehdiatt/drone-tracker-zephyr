/*
 * Minimal MPU6050 driver (accelerometer + gyroscope) over I2C.
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <zephyr/device.h>

/* Measurements converted to physical units */
struct mpu6050_data {
	float ax, ay, az;   /* acceleration, m/s² */
	float gx, gy, gz;   /* angular rate, deg/s */
	float temp_c;       /* internal chip temperature, deg C */
};

/* Checks the identity, wakes up and configures the sensor. Returns 0 on success. */
int mpu6050_init(const struct device *i2c);

/*
 * Measures the gyroscope bias: average of `samples` reads, one every
 * 20 ms. The board must stay STILL during the measurement.
 * Returns 0 on success.
 */
int mpu6050_calibrate_gyro(const struct device *i2c, int samples);

/* Sets the gyroscope bias (deg/s), then subtracted by mpu6050_read() */
void mpu6050_set_gyro_bias(float bx, float by, float bz);

/* Returns the gyroscope bias currently applied, in deg/s */
void mpu6050_get_gyro_bias(float *bx, float *by, float *bz);

/*
 * Reads the 6 axes in a single transaction, converts them to physical units
 * and applies the calibration corrections. Returns 0 on success,
 * -ENODATA if the sensor has restarted (all-zero data), or the I2C error.
 */
int mpu6050_read(const struct device *i2c, struct mpu6050_data *out);

#endif /* MPU6050_H */
