/*
 * Drone Tracking & Telemetry node - NUCLEO-WL55JC / Zephyr
 *
 * main initialises the hardware and starts the threads, then returns:
 *   imu    (prio 2): MPU6050 at 50 Hz, attitude, velocity/position, state
 *   output (prio 4): TEST / NORMAL / SIMU output, LED
 *   gps    (prio 5): NMEA reception by UART interrupt
 *   env    (prio 6): Si7021 and LDR every 2 s
 * The current mode (mode.c) is changed with button B1 (role B).
 *
 * A sensor missing at start-up does not block the system: its flag is set
 * and the frames keep being sent (SM5).
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>

#include "env.h"
#include "gps.h"
#include "imu.h"
#include "mode.h"
#include "mpu6050.h"
#include "output.h"
#include "rgb_led.h"

/*
 * Start-up mode. The spec requires TEST.
 * To test the Python simulator without button B1, set MODE_SIMU.
 */
#define START_MODE MODE_TEST

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c2));

int main(void)
{
	/* In SIMU, no text outside the frames (GR5) */
	const bool verbose = (START_MODE != MODE_SIMU);
/* Button B1: TEST -> NORMAL -> SIMU -> TEST */
	if (mode_button_init() != 0 && verbose) {
		printk("Warning: button B1 not available\n");
	}
	mode_set(START_MODE);

	if (verbose) {
		printk("\n=== Drone tracker: starting (mode %s) ===\n",
		       mode_name(START_MODE));
	}

	if (rgb_led_init() != 0 && verbose) {
		printk("Warning: RGB LED not available\n");
	}

	if (!device_is_ready(i2c)) {
		if (verbose) {
			printk("Error: I2C2 bus not ready, IMU and Si7021 unavailable\n");
		}
	} else {
		/* If the MPU6050 does not answer, the IMU thread re-initialises it every second */
		int ret = mpu6050_init(i2c);

		if (ret != 0 && verbose) {
			printk("Warning: MPU6050 not found (err %d), automatic retry\n", ret);
		}
		imu_start(i2c);
		env_start(i2c);
	}

	gps_init();
	output_start();

	if (verbose) {
		printk("IMU calibration: keep the board still and flat (~7 s)\n");
	}

	return 0;   /* the threads keep running */
}
