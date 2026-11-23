/*
 * Telemetry data shared between the threads.
 *
 * Rule: each section has ONE SINGLE writer thread (its owner).
 *   imu   -> IMU thread (role A)
 *   env   -> Si7021 reading, env thread (role A)
 *   gps   -> GPS thread (role B)
 *   light -> LDR reading, env thread (role B)
 *   state -> IMU thread (state detection)
 * The readers (TEST / NORMAL / SIMU output) take a complete and consistent
 * copy with telemetry_snapshot(), then format it outside the lock.
 *
 * Each section carries its own FLAGS bits (table 5 of the spec);
 * telemetry_snapshot() combines them into a single field.
 */

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

/* Bits of the FLAGS field of the SIMU frame (spec, table 5) */
#define FLAG_IMU_INVALID        0x0001  /* invalid IMU data / MPU6050 error */
#define FLAG_GPS_INVALID        0x0002  /* invalid GPS or no fix */
#define FLAG_LDR_INVALID        0x0004  /* invalid LDR, saturated or out of calibration */
#define FLAG_SI7021_INVALID     0x0008  /* invalid Si7021 / I2C error */
#define FLAG_IMPACT             0x0010  /* impact detected */
#define FLAG_CALIB_PENDING      0x0020  /* calibration pending or invalid */
#define FLAG_INERTIAL_ONLY      0x0040  /* position/velocity from integration only */
#define FLAG_YAW_UNRELIABLE     0x0080  /* unreliable yaw */
#define FLAGS_DEFINED_MASK      0x00FF  /* bits 8 to 15 reserved, always 0 */

enum tracker_state {
	STATE_IDLE,
	STATE_FLYING,
	STATE_PROBLEM,
};

struct imu_telemetry {
	float ax, ay, az;          /* m/s², calibrated */
	float gx, gy, gz;          /* deg/s, bias removed */
	float roll, pitch, yaw;    /* degrees, gyroscope integration */
	float x, y, z;             /* m, local position (integration, drifts) */
	float vx, vy, vz;          /* m/s, local velocity */
	bool calibrated;           /* gyroscope bias measured and valid */
	uint32_t samples;          /* number of successful reads */
	uint32_t read_errors;      /* number of failed reads */
	uint32_t reinits;          /* number of sensor re-initialisations */
	uint16_t flags;
};

struct env_telemetry {
	float temp_c;
	float rh_percent;
	uint16_t flags;
};

struct gps_telemetry {
	double lat, lon;           /* degrees, negative = S / W */
	float alt;                 /* m */
	uint8_t fix;               /* 0 = no fix */
	uint8_t sats;
	uint8_t hh, mm, ss;        /* UTC time */
	bool time_valid;
	uint16_t flags;
};

struct light_telemetry {
	float percent;             /* 0..100 */
	uint16_t raw;              /* average ADC value, printed in TEST to calibrate */
	uint16_t flags;
};

struct telemetry {
	struct imu_telemetry imu;
	struct env_telemetry env;
	struct gps_telemetry gps;
	struct light_telemetry light;
	enum tracker_state state;
	uint16_t flags;            /* combination of the flags of all sections */
};

/* Writes: reserved to the owner thread of each section */
void telemetry_set_imu(const struct imu_telemetry *imu);
void telemetry_set_env(const struct env_telemetry *env);
void telemetry_set_gps(const struct gps_telemetry *gps);
void telemetry_set_light(const struct light_telemetry *light);
void telemetry_set_state(enum tracker_state state);

/* Fast read of the combined flags only (without copying the whole structure) */
uint16_t telemetry_get_flags(void);

/* Read: complete and consistent copy, combined flags */
void telemetry_snapshot(struct telemetry *out);

#endif /* TELEMETRY_H */
