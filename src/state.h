/*
 * Tracker state detection: IDLE, FLYING or PROBLEM (SR7, NM5).
 * Pure logic, no hardware access: called at every IMU sample (50 Hz).
 */

#ifndef STATE_H
#define STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry.h"

/* What the IMU thread provides at every sample */
struct state_inputs {
	bool imu_valid;            /* the MPU6050 answers and its data is valid */
	bool env_valid;            /* the Si7021 answers (flag 0x0008 not set) */
	float a_norm;              /* |a| in m/s² */
	float g_ref;               /* g measured at rest during the calibration, m/s² */
	float gyro_norm;           /* |w| in deg/s, bias removed */
	float roll, pitch;         /* degrees */
};

/* Memory of the detector between two samples */
struct state_detector {
	int moving_count;          /* consecutive moving samples */
	int64_t last_motion_ms;    /* last moving sample */
	bool flying;
	int free_fall_count;       /* consecutive free-fall samples */
	int64_t problem_until_ms;  /* end of the PROBLEM hold after an impact/fall */
	int tilt_count;            /* consecutive over-tilted samples */
	int64_t env_invalid_since_ms;
	bool env_was_invalid;
};

/* Result of an update */
struct state_output {
	enum tracker_state state;
	bool impact;               /* -> flag 0x0010 */
};

void state_detector_init(struct state_detector *det);

struct state_output state_detector_update(struct state_detector *det,
					  const struct state_inputs *in,
					  int64_t now_ms);

#endif /* STATE_H */
