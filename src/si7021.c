/*
 * Minimal Si7021 driver: relative humidity and temperature.
 * Reference: Silicon Labs, Si7021-A20 datasheet (rev. 1.2).
 *
 * Main choice: "No Hold Master" mode. In "Hold Master" mode, the sensor
 * holds SCL low during the whole conversion (up to ~23 ms) and blocks the
 * I2C bus, and therefore also the MPU6050, which must be read every 20 ms.
 * In "No Hold" mode, we start the measurement, release the bus, and come
 * back later to read the result.
 */

#include "si7021.h"

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>

/* 7-bit I2C address (fixed) */
#define SI7021_ADDR                 0x40

/* Commands */
#define CMD_MEASURE_RH_NO_HOLD      0xF5   /* starts a humidity measurement */
#define CMD_READ_TEMP_FROM_RH       0xE0   /* temperature from the RH measurement */
#define CMD_RESET                   0xFE   /* software reset */
#define CMD_READ_USER_REG1          0xE7

/* User register after reset: RH 12 bits / T 14 bits, heater off */
#define USER_REG1_RESET_VALUE       0x3A

/*
 * Maximum conversion time (datasheet, table 2): RH 12 bits = 12 ms,
 * plus the 14-bit temperature done automatically = 10.8 ms.
 * Total ~23 ms: we wait 25 ms, then retry if the sensor has not
 * finished (it then answers NACK to the read).
 */
#define CONVERSION_WAIT_MS          25
#define READ_RETRIES                5
#define READ_RETRY_DELAY_MS         5

/* After a reset, the sensor is ready within 15 ms */
#define RESET_DELAY_MS              15

/*
 * CRC-8 from the datasheet: polynomial x^8 + x^5 + x^4 + 1 (0x31),
 * initial value 0x00, computed over the 2 bytes of the measurement.
 */
static uint8_t crc8(const uint8_t *data, size_t len)
{
	uint8_t crc = 0x00;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

int si7021_init(const struct device *i2c)
{
	uint8_t cmd = CMD_RESET;
	uint8_t user;
	int ret;

	ret = i2c_write(i2c, &cmd, 1, SI7021_ADDR);
	if (ret != 0) {
		return ret;
	}
	k_msleep(RESET_DELAY_MS);

	/* Checks that the sensor answers and is back to its default configuration */
	cmd = CMD_READ_USER_REG1;
	ret = i2c_write_read(i2c, SI7021_ADDR, &cmd, 1, &user, 1);
	if (ret != 0) {
		return ret;
	}
	return (user == USER_REG1_RESET_VALUE) ? 0 : -ENODEV;
}

int si7021_read(const struct device *i2c, struct si7021_data *out)
{
	uint8_t cmd = CMD_MEASURE_RH_NO_HOLD;
	uint8_t buf[3];   /* MSB, LSB, CRC */
	int ret;

	/* 1. Starts the measurement, then releases the bus during the conversion */
	ret = i2c_write(i2c, &cmd, 1, SI7021_ADDR);
	if (ret != 0) {
		return ret;
	}
	k_msleep(CONVERSION_WAIT_MS);

	/* 2. Reads the result: while the conversion is not finished, the sensor answers NACK */
	for (int attempt = 0; attempt < READ_RETRIES; attempt++) {
		ret = i2c_read(i2c, buf, sizeof(buf), SI7021_ADDR);
		if (ret == 0) {
			break;
		}
		k_msleep(READ_RETRY_DELAY_MS);
	}
	if (ret != 0) {
		return ret;
	}

	/* 3. Integrity check of the received data */
	if (crc8(buf, 2) != buf[2]) {
		return -EBADMSG;
	}

	uint16_t rh_code = ((uint16_t)buf[0] << 8) | buf[1];

	/* 4. Temperature measured during the humidity measurement: no new conversion */
	cmd = CMD_READ_TEMP_FROM_RH;
	ret = i2c_write_read(i2c, SI7021_ADDR, &cmd, 1, buf, 2);
	if (ret != 0) {
		return ret;
	}
	uint16_t t_code = ((uint16_t)buf[0] << 8) | buf[1];

	/* 5. Conversions (datasheet, sections 5.1.1 and 5.1.2) */
	float rh = 125.0f * rh_code / 65536.0f - 6.0f;

	/* The formula can give slightly less than 0 or more than 100: clamp it */
	if (rh < 0.0f) {
		rh = 0.0f;
	} else if (rh > 100.0f) {
		rh = 100.0f;
	}

	out->rh_percent = rh;
	out->temp_c = 175.72f * t_code / 65536.0f - 46.85f;

	return 0;
}
