/*
 * Tracker state detection (SR7, NM5).
 *
 * PROBLEM has priority (SR7). It is triggered by:
 *   - invalid IMU (MPU6050 missing or restarted): main sensor lost;
 *   - impact: |a| > 2.5 g, held for 5 s (flag 0x0010);
 *   - free fall: |a| < 0.3 g for 200 ms, held for 5 s (flag 0x0010);
 *   - abnormal tilt: |roll| or |pitch| > 60 deg for 2 s (drone upside down);
 *   - Si7021 in error for more than 10 s (persistent sensor error).
 * The lack of a GPS fix does NOT trigger PROBLEM (NM5). Neither does the LDR:
 * saturation in sunlight is not a failure.
 *
 * FLYING / IDLE, with hysteresis to avoid flickering:
 *   - a sample is "moving" if |w| > 10 deg/s or if |a| differs from g by more
 *     than 1 m/s². At rest, we measured |w| < 0.3 deg/s and |a| stable within
 *     ±0.1 m/s²: these thresholds leave a margin of about 10;
 *   - FLYING after 5 consecutive moving samples (100 ms);
 *   - back to IDLE after 3 s without any motion.
 */

#include "state.h"

#include <math.h>

#define G                       9.80665f

#define IMPACT_ACC              (2.5f * G)   /* m/s² */
#define FREE_FALL_ACC           (0.3f * G)   /* m/s² */
#define FREE_FALL_SAMPLES       10           /* 200 ms at 50 Hz */
#define PROBLEM_HOLD_MS         5000

#define TILT_LIMIT_DEG          60.0f
#define TILT_SAMPLES            100          /* 2 s at 50 Hz */

#define ENV_INVALID_LIMIT_MS    10000

#define MOVING_GYRO_DPS         10.0f
#define MOVING_ACC_DEV          1.0f         /* m/s² */
#define MOVING_SAMPLES          5            /* 100 ms at 50 Hz */
#define IDLE_AFTER_MS           3000

void state_detector_init(struct state_detector *det)
{
	det->moving_count = 0;
	det->last_motion_ms = 0;
	det->flying = false;
	det->free_fall_count = 0;
	det->problem_until_ms = 0;
	det->tilt_count = 0;
	det->env_invalid_since_ms = 0;
	det->env_was_invalid = false;
}

struct state_output state_detector_update(struct state_detector *det,
					  const struct state_inputs *in,
					  int64_t now_ms)
{
	struct state_output out = { .state = STATE_IDLE, .impact = false };
	bool problem = false;

	/* --- Persistent sensor error: Si7021 --- */
	if (!in->env_valid) {
		if (!det->env_was_invalid) {
			det->env_was_invalid = true;
			det->env_invalid_since_ms = now_ms;
		}
		if (now_ms - det->env_invalid_since_ms >= ENV_INVALID_LIMIT_MS) {
			problem = true;
		}
	} else {
		det->env_was_invalid = false;
	}

	/* --- IMU lost: nothing can be estimated about the motion any more --- */
	if (!in->imu_valid) {
		det->moving_count = 0;
		det->free_fall_count = 0;
		det->tilt_count = 0;
		out.impact = now_ms < det->problem_until_ms;
		out.state = STATE_PROBLEM;
		return out;
	}

	/* --- Impact and free fall (held for 5 s) --- */
	if (in->a_norm > IMPACT_ACC) {
		det->problem_until_ms = now_ms + PROBLEM_HOLD_MS;
	}

	det->free_fall_count = (in->a_norm < FREE_FALL_ACC) ? det->free_fall_count + 1 : 0;
	if (det->free_fall_count >= FREE_FALL_SAMPLES) {
		det->problem_until_ms = now_ms + PROBLEM_HOLD_MS;
	}

	if (now_ms < det->problem_until_ms) {
		out.impact = true;
		problem = true;
	}

	/* --- Persistent abnormal tilt --- */
	bool tilted = fabsf(in->roll) > TILT_LIMIT_DEG || fabsf(in->pitch) > TILT_LIMIT_DEG;

	det->tilt_count = tilted ? det->tilt_count + 1 : 0;
	if (det->tilt_count >= TILT_SAMPLES) {
		problem = true;
	}

	/* --- Motion: FLYING / IDLE with hysteresis --- */
	bool moving = in->gyro_norm > MOVING_GYRO_DPS ||
		      fabsf(in->a_norm - in->g_ref) > MOVING_ACC_DEV;

	if (moving) {
		det->moving_count++;
		det->last_motion_ms = now_ms;
		if (det->moving_count >= MOVING_SAMPLES) {
			det->flying = true;
		}
	} else {
		det->moving_count = 0;
		if (det->flying && now_ms - det->last_motion_ms >= IDLE_AFTER_MS) {
			det->flying = false;
		}
	}

	if (problem) {
		out.state = STATE_PROBLEM;   /* has priority (SR7) */
	} else {
		out.state = det->flying ? STATE_FLYING : STATE_IDLE;
	}
	return out;
}
