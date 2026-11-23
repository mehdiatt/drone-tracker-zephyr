/*
 * Minimal Si7021 driver (relative humidity + temperature) over I2C.
 */

#ifndef SI7021_H
#define SI7021_H

#include <stdbool.h>
#include <zephyr/device.h>

struct si7021_data {
	float rh_percent;   /* relative humidity, %, clamped to 0..100 */
	float temp_c;       /* temperature, deg C */
};

/* Software reset, then checks that the sensor answers. Returns 0 on success. */
int si7021_init(const struct device *i2c);

/*
 * Measures the humidity, then retrieves the temperature of the same
 * measurement. Blocks for about 25 ms (sensor conversion time) without
 * holding the I2C bus during that time. Returns 0 on success.
 */
int si7021_read(const struct device *i2c, struct si7021_data *out);

#endif /* SI7021_H */
