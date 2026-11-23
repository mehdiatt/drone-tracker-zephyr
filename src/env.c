/*
 * Environment thread: reads the Si7021 every 2 s and publishes to telemetry.
 *
 * The Si7021 shares the I2C2 bus with the MPU6050. The Zephyr I2C driver
 * serialises the transactions, and the "No Hold" mode of the Si7021 releases
 * the bus during its ~25 ms conversion: the IMU thread is therefore never
 * blocked.
 *
 * The LDR (role B) is read in the same thread and at the same period: light
 * changes slowly, 2 s is enough (NM2), and it saves one more thread.
 *
 * Robustness (SM5): on error, flag 0x0008 (Si7021) or 0x0004 (LDR) is set
 * and the last values are kept; the sensor is re-initialised at the next
 * period.
 */

#include "env.h"
#include "ldr.h"
#include "si7021.h"
#include "telemetry.h"

#include <errno.h>
#include <stdbool.h>
#include <zephyr/kernel.h>

#define ENV_STACK_SIZE  1024
#define ENV_PRIORITY    6      /* lower than the IMU: slow measurements */

K_THREAD_STACK_DEFINE(env_stack, ENV_STACK_SIZE);
static struct k_thread env_thread_data;

static const struct device *env_i2c;

static void env_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct env_telemetry st = { .flags = FLAG_SI7021_INVALID };
	struct si7021_data d;
	bool sensor_ready = false;

	struct light_telemetry light = { .flags = FLAG_LDR_INVALID };
	struct ldr_sample ls;
	bool ldr_ready = false;

	while (1) {
		if (!sensor_ready) {
			sensor_ready = (si7021_init(env_i2c) == 0);
		}

		if (sensor_ready && si7021_read(env_i2c, &d) == 0) {
			st.temp_c = d.temp_c;
			st.rh_percent = d.rh_percent;
			st.flags &= ~FLAG_SI7021_INVALID;
		} else {
			/* Last valid values kept; re-init at the next round */
			st.flags |= FLAG_SI7021_INVALID;
			sensor_ready = false;
		}

		telemetry_set_env(&st);

		/* --- LDR --- */
		if (!ldr_ready) {
			ldr_ready = (ldr_init() == 0);
		}

		if (ldr_ready && ldr_read(&ls) == 0) {
			light.raw = ls.raw;
			light.percent = ls.percent;
			if (ls.valid) {
				light.flags &= ~FLAG_LDR_INVALID;
			} else {
				/* Saturated or out of calibration: value kept, but flagged */
				light.flags |= FLAG_LDR_INVALID;
			}
		} else {
			light.flags |= FLAG_LDR_INVALID;
			ldr_ready = false;
		}

		telemetry_set_light(&light);
		k_sleep(K_MSEC(ENV_PERIOD_MS));
	}
}

int env_start(const struct device *i2c)
{
	if (i2c == NULL) {
		return -EINVAL;
	}
	env_i2c = i2c;

	k_thread_create(&env_thread_data, env_stack,
			K_THREAD_STACK_SIZEOF(env_stack),
			env_thread, NULL, NULL, NULL,
			ENV_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&env_thread_data, "env");

	return 0;
}
