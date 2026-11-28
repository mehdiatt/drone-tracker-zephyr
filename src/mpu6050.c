/*
 * Minimal MPU6050 driver: register configuration and measurement reading.
 * Reference: MPU-6000/MPU-6050 Register Map and Descriptions (TDK InvenSense).
 */

#include "mpu6050.h"

#include <errno.h>
#include <stdbool.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>

/* 7-bit I2C address (AD0 pin tied to ground) */
#define MPU6050_ADDR            0x68

/* Registers used */
#define REG_SMPLRT_DIV          0x19
#define REG_CONFIG              0x1A
#define REG_GYRO_CONFIG         0x1B
#define REG_ACCEL_CONFIG        0x1C
#define REG_ACCEL_XOUT_H        0x3B   /* start of the 14-byte data block */
#define REG_PWR_MGMT_1          0x6B
#define REG_WHO_AM_I            0x75

#define WHO_AM_I_VALUE          0x68

/* PWR_MGMT_1 */
#define PWR_DEVICE_RESET        0x80   /* bit 7: resets all registers */
#define PWR_WAKE_INTERNAL_OSC   0x00   /* SLEEP = 0, clock = internal 8 MHz oscillator */
#define PWR_WAKE_PLL_GYROX      0x01   /* SLEEP = 0, clock = X gyroscope PLL */

/* Sample rate: 1 kHz / (1 + 19) = 50 Hz (DLPF enabled) */
#define SMPLRT_DIV_50HZ         19

/* CONFIG: DLPF_CFG = 4 -> bandwidth ~21 Hz (accel.) / ~20 Hz (gyro) */
#define CONFIG_DLPF_20HZ        0x04

/* GYRO_CONFIG: FS_SEL = 2 (bits 4:3) -> ±1000 deg/s */
#define GYRO_FS_1000DPS          (2 << 3)
#define GYRO_SENS_LSB_PER_DPS   32.8f

/* ACCEL_CONFIG: AFS_SEL = 2 (bits 4:3) -> ±8 g */
#define ACCEL_FS_8G             (2 << 3)
#define ACCEL_SENS_LSB_PER_G    4096.0f

#define STANDARD_GRAVITY        9.80665f

/*
 * Accelerometer calibration (measured by hand, two-position method).
 * For each axis: measurement at +1 g (m_plus) and at -1 g (m_minus), board still.
 *   offset = (m_plus + m_minus) / 2
 *   gain   = 9.80665 / ((m_plus - m_minus) / 2)
 *   corrected value = (measurement - offset) * gain
 *
 * Z axis measured: m_plus = +8.22,  m_minus = -11.80 -> offset -1.79, gain 0.980
 * X axis measured: m_plus = +10.34, m_minus = -9.36  -> offset +0.49, gain 0.9956
 * Y axis measured: m_plus = +9.84,  m_minus = -9.76  -> offset +0.04, gain 1.0007
 */
#define ACC_X_OFFSET            0.49f
#define ACC_X_GAIN              0.9956f
#define ACC_Y_OFFSET            0.04f
#define ACC_Y_GAIN              1.0007f
#define ACC_Z_OFFSET            (-1.79f)
#define ACC_Z_GAIN              0.980f

/*
 * Gyroscope Z gain (yaw calibration): 90 deg / measured yaw for a 90 deg turn.
 * Mean of 5 quarter turns on 28/11/2026: 89.66 deg -> 1.0038.
 */
#define GYRO_Z_GAIN             1.0038f

/* Gyroscope bias, set by mpu6050_calibrate_gyro() or mpu6050_set_gyro_bias() */
static float gyro_bias_x, gyro_bias_y, gyro_bias_z;

/* Combines two bytes (most significant first) into a signed 16-bit integer */
static inline int16_t be16_to_s16(const uint8_t *p)
{
	return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int write_reg(const struct device *i2c, uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(i2c, MPU6050_ADDR, reg, val);
}

/*
 * Writes a register, then reads it back to check that the value was taken.
 * Retries up to 3 times in case of a transient bus error.
 * No printing here: the driver must never write to the console
 * (in SIMU mode, only the output thread is allowed to write).
 */
#define WRITE_RETRIES 3

static int write_reg_checked(const struct device *i2c, uint8_t reg, uint8_t val)
{
	uint8_t readback;
	int ret = -EIO;

	for (int attempt = 0; attempt < WRITE_RETRIES; attempt++) {
		if (attempt > 0) {
			k_msleep(5);
		}

		ret = write_reg(i2c, reg, val);
		if (ret != 0) {
			continue;
		}

		ret = i2c_reg_read_byte(i2c, MPU6050_ADDR, reg, &readback);
		if (ret != 0) {
			continue;
		}

		if (readback == val) {
			return 0;
		}
		ret = -EIO;
	}
	return ret;
}

int mpu6050_init(const struct device *i2c)
{
	uint8_t who;
	uint8_t pwr;
	int ret;

	/* 1. Identity */
	ret = i2c_reg_read_byte(i2c, MPU6050_ADDR, REG_WHO_AM_I, &who);
	if (ret != 0) {
		return ret;
	}
	if (who != WHO_AM_I_VALUE) {
		return -ENODEV;
	}

	/* 2. Full reset, then wait for the sensor to restart */
	ret = write_reg(i2c, REG_PWR_MGMT_1, PWR_DEVICE_RESET);
	if (ret != 0) {
		return ret;
	}
	k_msleep(100);

	/*
	 * 3. Wake up on the internal oscillator (the sensor starts in sleep mode).
	 * The internal oscillator is stable immediately: the registers can be
	 * configured without any risk of the I2C interface dropping out.
	 */
	ret = write_reg_checked(i2c, REG_PWR_MGMT_1, PWR_WAKE_INTERNAL_OSC);
	if (ret != 0) {
		return ret;
	}
	k_msleep(10);

	/* 4. Filter, sample rate and measurement ranges */
	ret = write_reg_checked(i2c, REG_CONFIG, CONFIG_DLPF_20HZ);
	if (ret == 0) {
		ret = write_reg_checked(i2c, REG_SMPLRT_DIV, SMPLRT_DIV_50HZ);
	}
	if (ret == 0) {
		ret = write_reg_checked(i2c, REG_GYRO_CONFIG, GYRO_FS_1000DPS);
	}
	if (ret == 0) {
		ret = write_reg_checked(i2c, REG_ACCEL_CONFIG, ACCEL_FS_8G);
	}
	if (ret != 0) {
		return ret;
	}

	/*
	 * 5. Switch last to the X gyroscope PLL, which is more stable.
	 * The gyroscope takes ~30 ms to start (datasheet) and the I2C may not
	 * answer during the clock change: we wait 100 ms before checking.
	 */
	ret = write_reg(i2c, REG_PWR_MGMT_1, PWR_WAKE_PLL_GYROX);
	if (ret != 0) {
		return ret;
	}
	k_msleep(100);

	ret = i2c_reg_read_byte(i2c, MPU6050_ADDR, REG_PWR_MGMT_1, &pwr);
	if (ret != 0) {
		return ret;
	}
	return (pwr == PWR_WAKE_PLL_GYROX) ? 0 : -EIO;
}

/* Read converted to physical units, WITHOUT calibration correction */
static int read_uncalibrated(const struct device *i2c, struct mpu6050_data *out)
{
	uint8_t buf[14];
	int ret;

	/* The 14 bytes are read in a single transaction: the 6 axes come from the same instant */
	ret = i2c_burst_read(i2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, buf, sizeof(buf));
	if (ret != 0) {
		return ret;
	}

	/*
	 * Sensor restarted (short power cut): it comes back in sleep mode with
	 * all its data registers at zero, while still answering on the bus.
	 * A real measurement is never entirely zero (gravity is always present),
	 * so 14 bytes at zero = invalid data.
	 */
	bool all_zero = true;

	for (size_t i = 0; i < sizeof(buf); i++) {
		if (buf[i] != 0) {
			all_zero = false;
			break;
		}
	}
	if (all_zero) {
		return -ENODATA;
	}

	/* Order: AX, AY, AZ, TEMP, GX, GY, GZ (2 bytes each) */
	const float a_scale = STANDARD_GRAVITY / ACCEL_SENS_LSB_PER_G;

	out->ax = be16_to_s16(&buf[0]) * a_scale;
	out->ay = be16_to_s16(&buf[2]) * a_scale;
	out->az = be16_to_s16(&buf[4]) * a_scale;

	out->temp_c = be16_to_s16(&buf[6]) / 340.0f + 36.53f;

	out->gx = be16_to_s16(&buf[8])  / GYRO_SENS_LSB_PER_DPS;
	out->gy = be16_to_s16(&buf[10]) / GYRO_SENS_LSB_PER_DPS;
	out->gz = be16_to_s16(&buf[12]) / GYRO_SENS_LSB_PER_DPS;

	return 0;
}

int mpu6050_calibrate_gyro(const struct device *i2c, int samples)
{
	struct mpu6050_data d;
	float sx = 0.0f, sy = 0.0f, sz = 0.0f;
	int ret;

	if (samples <= 0) {
		return -EINVAL;
	}

	for (int i = 0; i < samples; i++) {
		ret = read_uncalibrated(i2c, &d);
		if (ret != 0) {
			return ret;
		}
		sx += d.gx;
		sy += d.gy;
		sz += d.gz;
		k_msleep(20);   /* a new sample every 20 ms (50 Hz) */
	}

	gyro_bias_x = sx / samples;
	gyro_bias_y = sy / samples;
	gyro_bias_z = sz / samples;

	return 0;
}

void mpu6050_set_gyro_bias(float bx, float by, float bz)
{
	gyro_bias_x = bx;
	gyro_bias_y = by;
	gyro_bias_z = bz;
}

void mpu6050_get_gyro_bias(float *bx, float *by, float *bz)
{
	*bx = gyro_bias_x;
	*by = gyro_bias_y;
	*bz = gyro_bias_z;
}

int mpu6050_read(const struct device *i2c, struct mpu6050_data *out)
{
	int ret = read_uncalibrated(i2c, out);

	if (ret != 0) {
		return ret;
	}

	/* Accelerometer: offset and gain correction (two-position calibration) */
	out->ax = (out->ax - ACC_X_OFFSET) * ACC_X_GAIN;
	out->ay = (out->ay - ACC_Y_OFFSET) * ACC_Y_GAIN;
	out->az = (out->az - ACC_Z_OFFSET) * ACC_Z_GAIN;

	/* Gyroscope: subtraction of the measured bias, then Z gain (yaw) */
	out->gx -= gyro_bias_x;
	out->gy -= gyro_bias_y;
	out->gz = (out->gz - gyro_bias_z) * GYRO_Z_GAIN;

	return 0;
}
