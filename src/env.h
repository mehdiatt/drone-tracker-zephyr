/*
 * Environment thread: temperature and humidity (Si7021) every 2 s.
 */

#ifndef ENV_H
#define ENV_H

#include <zephyr/device.h>

/* NM2 suggests 2 to 5 s; 2 s is also enough for TEST MODE (TM2) */
#define ENV_PERIOD_MS 2000

/* Starts the thread. The Si7021 is initialised by the thread itself. */
int env_start(const struct device *i2c);

#endif /* ENV_H */
