/*
 * Sliding statistics over the last 30 seconds (NM4).
 *
 * Quantities tracked: light, temperature, humidity, |a| and |w|.
 * For each one: mean, minimum and maximum, computed only on valid samples
 * (a sensor in error does not enter the statistics).
 *
 * Usage: a single thread (the output thread) calls stats_add() at every
 * wake-up (100 ms) and stats_get() when printing the NORMAL report.
 * No other thread: no mutex needed.
 */

#ifndef STATS_H
#define STATS_H

#include <stdint.h>

#include "telemetry.h"

/* Length of the sliding window */
#define STATS_WINDOW_S  30

enum stats_quantity {
	STAT_LIGHT,     /* % */
	STAT_TEMP,      /* deg C */
	STAT_RH,        /* % */
	STAT_ACC,       /* |a| in m/s², gravity included (~9.8 at rest) */
	STAT_GYR,       /* |w| in deg/s */
	STAT_COUNT
};

struct stats_result {
	float mean;
	float min;
	float max;
	uint32_t n;     /* number of valid samples in the window (0 = none) */
};

/* Adds one sample; to be called every OUTPUT_TICK_MS (100 ms) */
void stats_add(const struct telemetry *t);

/*
 * Computes the statistics of each quantity over the window.
 * Returns the number of complete seconds covered: 30 in steady state,
 * fewer right after start-up, while the window fills up.
 */
int stats_get(struct stats_result out[STAT_COUNT]);

#endif /* STATS_H */
