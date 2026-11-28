/*
 * IMU thread.
 *
 * Timing: a periodic 20 ms k_timer wakes the thread up, and the thread sleeps
 * between two samples (k_timer_status_sync), so there is no polling.
 *
 * Gyroscope calibration: non-blocking, done inside the 50 Hz loop.
 * 100 samples (2 s) are accumulated. If the board moved during that time,
 * the calibration is rejected and starts again; flag 0x0020 stays set.
 *
 * Attitude (SR4): Euler numerical integration of the angular rates, starting
 * from a zero orientation. We use the relation between the sensor angular
 * rates (p, q, r) and the derivatives of the Euler angles (roll, pitch, yaw),
 * rather than a simple axis-by-axis integration, which is only correct for
 * small angles. Limitations (discussed in the report): accumulated drift and
 * no absolute heading reference for the yaw.
 *
 * Local velocity and position: the acceleration is rotated into the local
 * frame using the estimated angles, g is removed, then it is integrated twice
 * (Euler). The velocity is never forced to zero: it comes only from the
 * integration of the measured acceleration, whatever the tracker state.
 * Drift is therefore unavoidable (flag 0x0040 always set). It is limited only
 * by the quality of the calibration (accelerometer offsets/gains, initial
 * alignment, gyroscope bias) and by a deadband on small accelerations, which
 * removes the sensor noise at rest.
 *
 * State (IDLE / FLYING / PROBLEM): decided at every sample by state.c.
 *
 * Robustness (GR3): if the MPU6050 stops answering or has restarted, flag
 * 0x0001 is set, the last valid values are kept, and the sensor is
 * re-initialised automatically every second.
 */

#include "imu.h"
#include "mpu6050.h"
#include "state.h"
#include "telemetry.h"

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <zephyr/kernel.h>

/* ---------- Parameters (justified in the comments) ---------- */

#define IMU_STACK_SIZE          2048
#define IMU_PRIORITY            2      /* the highest of the application */

/* Calibration: 100 samples at 50 Hz = 2 s */
#define CALIB_SAMPLES           100

/*
 * Stillness during calibration. At rest, the measured gyroscope noise
 * (20 Hz filter) varies by less than 0.5 deg/s: a max - min spread above
 * 2 deg/s on one axis means that the board moved.
 */
#define CALIB_GYRO_SPREAD_DPS   2.0f

/* The acceleration norm must stay close to g (here ±1 m/s²) */
#define STANDARD_GRAVITY        9.80665f
#define CALIB_ACC_TOLERANCE     1.0f

/*
 * Warm-up: right after a (re)initialisation, the gyroscope bias changes while
 * the chip warms up (measured: ~0.15 deg/s of variation in the following
 * seconds). We wait 5 s before calibrating.
 */
#define WARMUP_MS               5000

/*
 * Bias tracking at rest. If the board is still (each gyroscope axis below
 * 1 deg/s once the bias is removed, |a| within ±0.5 m/s² of g) for 1 s,
 * the bias is slowly corrected (time constant 5 s) towards the measured
 * value. The attitude is still integrated from the gyroscope only (SR4):
 * only the estimate of its bias improves. Limitation: a real rotation slower
 * than 1 deg/s and lasting very long would partly be taken for bias.
 */
#define STILL_GYRO_DPS          1.0f
#define STILL_ACC_TOLERANCE     0.5f
#define STILL_SAMPLES           50     /* 1 s at 50 Hz */
#define BIAS_TRACK_TAU_S        5.0f

/* After 3 consecutive failed reads (60 ms), the IMU is declared invalid */
#define ERRORS_BEFORE_INVALID   3

/* The sensor re-initialisation is attempted every second */
#define REINIT_PERIOD_MS        1000

/*
 * Unreliable yaw (flag 0x0080). Without a magnetometer, nothing corrects the
 * yaw drift. With a measured residual bias of about 0.1 deg/s, the error
 * exceeds 5 deg after 50 s: beyond that, the yaw is flagged as unreliable.
 */
#define GYRO_RESIDUAL_BIAS_DPS  0.1f
#define YAW_DRIFT_BUDGET_DEG    5.0f

/*
 * Deadband on the linear acceleration. At rest, |a| fluctuates by about
 * ±0.1 m/s²: below 0.2 m/s², we consider that there is no real acceleration,
 * otherwise this noise, integrated twice, makes the position drift even when
 * the board is lying still.
 */
#define ACC_DEADBAND            0.2f

/* Limits of the SIMU frame fields (sIII.dd and sIIII.dd) */
#define MAX_SPEED               999.99f
#define MAX_POSITION            9999.99f

/* Safeguard against gimbal lock (pitch close to ±90 deg) */
#define MIN_COS_PITCH           0.1f

#define DEG2RAD                 0.017453293f
#define RAD2DEG                 57.29578f

/* ---------- Thread and timer ---------- */

K_THREAD_STACK_DEFINE(imu_stack, IMU_STACK_SIZE);
static struct k_thread imu_thread_data;
K_TIMER_DEFINE(imu_timer, NULL, NULL);

static const struct device *imu_i2c;

/* ---------- Gyroscope calibration ---------- */

struct calib_state {
	int count;
	float sum[3];              /* gyroscope */
	float asum[3];             /* accelerometer */
	float min[3], max[3];
	bool moved;
};

static void calib_reset(struct calib_state *c)
{
	c->count = 0;
	c->moved = false;
	for (int i = 0; i < 3; i++) {
		c->sum[i] = 0.0f;
		c->asum[i] = 0.0f;
		c->min[i] = INFINITY;
		c->max[i] = -INFINITY;
	}
}

/* Adds one sample; returns true when the calibration window is full */
static bool calib_add(struct calib_state *c, const struct mpu6050_data *d)
{
	const float g[3] = { d->gx, d->gy, d->gz };
	const float a[3] = { d->ax, d->ay, d->az };
	float a_norm = sqrtf(d->ax * d->ax + d->ay * d->ay + d->az * d->az);

	if (fabsf(a_norm - STANDARD_GRAVITY) > CALIB_ACC_TOLERANCE) {
		c->moved = true;
	}

	for (int i = 0; i < 3; i++) {
		c->sum[i] += g[i];
		c->asum[i] += a[i];
		c->min[i] = fminf(c->min[i], g[i]);
		c->max[i] = fmaxf(c->max[i], g[i]);
		if (c->max[i] - c->min[i] > CALIB_GYRO_SPREAD_DPS) {
			c->moved = true;
		}
	}

	c->count++;
	return c->count >= CALIB_SAMPLES;
}

/* ---------- Attitude ---------- */

static float wrap_180(float angle)
{
	while (angle > 180.0f) {
		angle -= 360.0f;
	}
	while (angle <= -180.0f) {
		angle += 360.0f;
	}
	return angle;
}

/*
 * One Euler integration step of the Euler angles (aeronautical Z-Y-X
 * convention: yaw, then pitch, then roll). p, q, r = angular rates around
 * the sensor X, Y, Z axes.
 *   roll'  = p + (q sin(roll) + r cos(roll)) tan(pitch)
 *   pitch' = q cos(roll) - r sin(roll)
 *   yaw'   = (q sin(roll) + r cos(roll)) / cos(pitch)
 */
static void attitude_step(struct imu_telemetry *s, const struct mpu6050_data *d, float dt)
{
	const float p = d->gx * DEG2RAD;
	const float q = d->gy * DEG2RAD;
	const float r = d->gz * DEG2RAD;

	const float phi = s->roll * DEG2RAD;
	const float theta = s->pitch * DEG2RAD;

	const float s_phi = sinf(phi);
	const float c_phi = cosf(phi);
	float c_theta = cosf(theta);

	if (fabsf(c_theta) < MIN_COS_PITCH) {
		c_theta = copysignf(MIN_COS_PITCH, c_theta);
	}
	const float tan_theta = sinf(theta) / c_theta;

	const float roll_dot = p + (q * s_phi + r * c_phi) * tan_theta;
	const float pitch_dot = q * c_phi - r * s_phi;
	const float yaw_dot = (q * s_phi + r * c_phi) / c_theta;

	s->roll = wrap_180(s->roll + roll_dot * dt * RAD2DEG);
	s->pitch = fmaxf(-90.0f, fminf(90.0f, s->pitch + pitch_dot * dt * RAD2DEG));
	s->yaw = wrap_180(s->yaw + yaw_dot * dt * RAD2DEG);
}

/* ---------- Velocity and position ---------- */

/*
 * Initial alignment, measured during the calibration. SR4 assumes a zero
 * initial orientation (board lying flat): the mean m of the acceleration at
 * rest should therefore be (0, 0, g). The remaining difference (residual X/Y
 * offsets, board not perfectly level) is removed in the sensor frame, and
 * g_ref = |m| is used as the reference gravity (it absorbs the scale error).
 * Without this, an offset of 0.5 m/s² on Y would make the position drift by
 * 0.25 x t² metres.
 */
static float acc_align[3];
static float g_ref = STANDARD_GRAVITY;

static float clampf(float v, float lim)
{
	return fmaxf(-lim, fminf(lim, v));
}

static float deadband(float v)
{
	return (fabsf(v) < ACC_DEADBAND) ? 0.0f : v;
}

/*
 * Rotation matrix sensor -> local frame, Z-Y-X convention
 * (R = Rz(yaw) Ry(pitch) Rx(roll)), consistent with attitude_step().
 * Lying flat at rest, the accelerometer measures +g on Z: g is removed from
 * the local Z axis.
 */
static void motion_step(struct imu_telemetry *s, const struct mpu6050_data *d,
			float dt)
{
	const float bx = d->ax - acc_align[0];
	const float by = d->ay - acc_align[1];
	const float bz = d->az - acc_align[2];

	const float sf = sinf(s->roll * DEG2RAD), cf = cosf(s->roll * DEG2RAD);
	const float st = sinf(s->pitch * DEG2RAD), ct = cosf(s->pitch * DEG2RAD);
	const float sp = sinf(s->yaw * DEG2RAD), cp = cosf(s->yaw * DEG2RAD);

	float ax = cp * ct * bx + (cp * st * sf - sp * cf) * by + (cp * st * cf + sp * sf) * bz;
	float ay = sp * ct * bx + (sp * st * sf + cp * cf) * by + (sp * st * cf - cp * sf) * bz;
	float az = -st * bx + ct * sf * by + ct * cf * bz - g_ref;

	ax = deadband(ax);
	ay = deadband(ay);
	az = deadband(az);

	/* v += a.dt, then p += v.dt (Euler), in every state */
	s->vx = clampf(s->vx + ax * dt, MAX_SPEED);
	s->vy = clampf(s->vy + ay * dt, MAX_SPEED);
	s->vz = clampf(s->vz + az * dt, MAX_SPEED);

	s->x = clampf(s->x + s->vx * dt, MAX_POSITION);
	s->y = clampf(s->y + s->vy * dt, MAX_POSITION);
	s->z = clampf(s->z + s->vz * dt, MAX_POSITION);
}

/* ---------- Publishing: IMU telemetry + tracker state ---------- */

static enum tracker_state publish(struct imu_telemetry *st, struct state_detector *det,
				  bool imu_valid, const struct mpu6050_data *d)
{
	struct state_inputs in = {
		.imu_valid = imu_valid,
		.env_valid = !(telemetry_get_flags() & FLAG_SI7021_INVALID),
		.a_norm = g_ref,       /* no new sample: no motion */
		.g_ref = g_ref,
		.gyro_norm = 0.0f,
		.roll = st->roll,
		.pitch = st->pitch,
	};

	if (d != NULL) {
		in.a_norm = sqrtf(d->ax * d->ax + d->ay * d->ay + d->az * d->az);
		in.gyro_norm = sqrtf(d->gx * d->gx + d->gy * d->gy + d->gz * d->gz);
	}

	struct state_output out = state_detector_update(det, &in, k_uptime_get());

	if (out.impact) {
		st->flags |= FLAG_IMPACT;
	} else {
		st->flags &= ~FLAG_IMPACT;
	}

	telemetry_set_imu(st);
	telemetry_set_state(out.state);
	return out.state;
}

/* ---------- Main loop of the thread ---------- */

static void imu_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct imu_telemetry st = { 0 };
	struct calib_state calib;
	struct mpu6050_data d;
	struct state_detector det;

	bool sensor_ok = true;
	bool attitude_lost = false;   /* rotations missed during a failure */
	int consecutive_errors = 0;
	int64_t last_reinit_ms = 0;
	float seconds_since_calib = 0.0f;
	int still_count = 0;
	int64_t warmup_start_ms = k_uptime_get();

	/* At start-up: calibration pending, inertial integration only */
	st.flags = FLAG_CALIB_PENDING | FLAG_INERTIAL_ONLY | FLAG_YAW_UNRELIABLE;
	mpu6050_set_gyro_bias(0.0f, 0.0f, 0.0f);
	calib_reset(&calib);
	state_detector_init(&det);

	int64_t last_ticks = k_uptime_ticks();

	k_timer_start(&imu_timer, K_MSEC(IMU_PERIOD_MS), K_MSEC(IMU_PERIOD_MS));

	while (1) {
		/* Sleeps until the next timer expiry (no polling) */
		k_timer_status_sync(&imu_timer);

		/* dt is measured, rather than assumed equal to 20 ms */
		int64_t now_ticks = k_uptime_ticks();
		float dt = (float)k_ticks_to_us_near64(now_ticks - last_ticks) * 1e-6f;

		last_ticks = now_ticks;

		/* --- Sensor failure: periodic re-initialisation attempt --- */
		if (!sensor_ok) {
			if (k_uptime_get() - last_reinit_ms >= REINIT_PERIOD_MS) {
				last_reinit_ms = k_uptime_get();
				if (mpu6050_init(imu_i2c) == 0) {
					/*
					 * The attitude was lost during the failure: restart as
					 * at power-up (warm-up, calibration, zero orientation).
					 */
					sensor_ok = true;
					consecutive_errors = 0;
					st.reinits++;
					st.calibrated = false;
					st.flags |= FLAG_CALIB_PENDING;
					st.roll = st.pitch = st.yaw = 0.0f;
					st.x = st.y = st.z = 0.0f;
					st.vx = st.vy = st.vz = 0.0f;
					mpu6050_set_gyro_bias(0.0f, 0.0f, 0.0f);
					calib_reset(&calib);
					warmup_start_ms = k_uptime_get();
				}
			}
			publish(&st, &det, false, NULL);
			continue;
		}

		/* --- Read --- */
		if (mpu6050_read(imu_i2c, &d) != 0) {
			st.read_errors++;
			consecutive_errors++;
			if (consecutive_errors >= ERRORS_BEFORE_INVALID) {
				sensor_ok = false;
				attitude_lost = true;
				st.flags |= FLAG_IMU_INVALID | FLAG_YAW_UNRELIABLE;
				last_reinit_ms = k_uptime_get();
			}
			/* The last valid values stay published */
			publish(&st, &det, sensor_ok, NULL);
			continue;
		}

		consecutive_errors = 0;
		st.flags &= ~FLAG_IMU_INVALID;
		st.samples++;

		st.ax = d.ax;
		st.ay = d.ay;
		st.az = d.az;
		st.gx = d.gx;
		st.gy = d.gy;
		st.gz = d.gz;

		/* --- Gyroscope calibration (non-blocking), after the warm-up --- */
		if (!st.calibrated) {
			if (k_uptime_get() - warmup_start_ms < WARMUP_MS) {
				publish(&st, &det, true, &d);
				continue;
			}
			if (calib_add(&calib, &d)) {
				if (!calib.moved) {
					mpu6050_set_gyro_bias(calib.sum[0] / calib.count,
							      calib.sum[1] / calib.count,
							      calib.sum[2] / calib.count);
					/* Initial alignment of the accelerometer */
					const float mx = calib.asum[0] / calib.count;
					const float my = calib.asum[1] / calib.count;
					const float mz = calib.asum[2] / calib.count;

					g_ref = sqrtf(mx * mx + my * my + mz * mz);
					acc_align[0] = mx;
					acc_align[1] = my;
					acc_align[2] = mz - g_ref;

					st.calibrated = true;
					st.flags &= ~(FLAG_CALIB_PENDING | FLAG_YAW_UNRELIABLE);

					/* SR4: zero initial orientation */
					st.roll = 0.0f;
					st.pitch = 0.0f;
					st.yaw = 0.0f;
					st.x = st.y = st.z = 0.0f;
					st.vx = st.vy = st.vz = 0.0f;
					attitude_lost = false;
					seconds_since_calib = 0.0f;
				} else {
					/* The board moved: start again */
					calib_reset(&calib);
				}
			}
			publish(&st, &det, true, &d);
			continue;
		}

		/* --- Bias tracking while the board is still --- */
		float a_norm = sqrtf(d.ax * d.ax + d.ay * d.ay + d.az * d.az);
		bool still = fabsf(d.gx) < STILL_GYRO_DPS &&
			     fabsf(d.gy) < STILL_GYRO_DPS &&
			     fabsf(d.gz) < STILL_GYRO_DPS &&
			     fabsf(a_norm - g_ref) < STILL_ACC_TOLERANCE;

		still_count = still ? still_count + 1 : 0;
		if (still_count >= STILL_SAMPLES) {
			float bx, by, bz;
			const float alpha = dt / BIAS_TRACK_TAU_S;

			/* d.gx = measurement - bias: the residual is the bias error */
			mpu6050_get_gyro_bias(&bx, &by, &bz);
			mpu6050_set_gyro_bias(bx + alpha * d.gx,
					      by + alpha * d.gy,
					      bz + alpha * d.gz);
		}

		/* --- Attitude, then velocity and position --- */
		attitude_step(&st, &d, dt);
		motion_step(&st, &d, dt);
		seconds_since_calib += dt;

		bool yaw_drifted = seconds_since_calib * GYRO_RESIDUAL_BIAS_DPS >
				   YAW_DRIFT_BUDGET_DEG;

		if (attitude_lost || yaw_drifted) {
			st.flags |= FLAG_YAW_UNRELIABLE;
		} else {
			st.flags &= ~FLAG_YAW_UNRELIABLE;
		}

		publish(&st, &det, true, &d);
	}
}

int imu_start(const struct device *i2c)
{
	if (i2c == NULL) {
		return -EINVAL;
	}
	imu_i2c = i2c;

	k_thread_create(&imu_thread_data, imu_stack,
			K_THREAD_STACK_SIZEOF(imu_stack),
			imu_thread, NULL, NULL, NULL,
			IMU_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&imu_thread_data, "imu");

	return 0;
}
