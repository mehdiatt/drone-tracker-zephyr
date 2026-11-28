/*
 * Output thread.
 *
 * A 100 ms k_timer wakes the thread up (k_timer_status_sync: no polling).
 * At each wake-up:
 *   - it reads the current mode (mode_get) and updates the LED;
 *   - in SIMU, it sends one frame at every wake-up (10 Hz);
 *   - in TEST, one report every 20 wake-ups (2 s); in NORMAL, every 50 (5 s).
 * A mode change is therefore taken into account in less than 100 ms, and the
 * first report of the new mode is sent immediately.
 *
 * NM4 statistics: at each wake-up, whatever the mode, the sample is added to
 * the 30 s sliding window (stats.c); in NORMAL, the mean, min and max of each
 * quantity are printed every 30 s.
 *
 * Only this thread writes to the console: in SIMU, no other text can slip in
 * between two frames (GR5, SM6), provided that no other code calls printk
 * while in this mode.
 *
 * The SIMU frames are written byte by byte with uart_poll_out() and not with
 * printk: the Zephyr console adds a '\r' before every '\n', which would give
 * "\r\r\n" and a 222-character frame instead of 221.
 */

#include "output.h"
#include "mode.h"
#include "rgb_led.h"
#include "simu_frame.h"
#include "stats.h"
#include "telemetry.h"

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#define OUTPUT_STACK_SIZE 2048
#define OUTPUT_PRIORITY   4      /* after the IMU (2), before GPS (5) and env (6) */

#define TEST_TICKS   (OUTPUT_TEST_PERIOD_MS / OUTPUT_TICK_MS)     /* 20 */
#define NORMAL_TICKS (OUTPUT_NORMAL_PERIOD_MS / OUTPUT_TICK_MS)   /* 50 */
#define STATS_TICKS  (STATS_WINDOW_S * 1000 / OUTPUT_TICK_MS)     /* 300 */

K_THREAD_STACK_DEFINE(output_stack, OUTPUT_STACK_SIZE);
static struct k_thread output_thread_data;
K_TIMER_DEFINE(output_timer, NULL, NULL);

/* Console = LPUART1 through the ST-LINK (chosen by the board: zephyr,console) */
static const struct device *const console_uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static const char *const state_names[] = { "IDLE", "FLYING", "PROBLEM" };

/* ---------- Readable output (TEST / NORMAL) ---------- */

/*
 * Prints v in fixed point, without depending on printk's float support or
 * variable field widths: e.g. put_fixed(9.81, true, 3, 2) -> "+009.81".
 */
static void put_fixed(double v, bool with_sign, int int_digits, int dec_digits)
{
	char buf[24];
	int n = 0;
	long scale = 1;
	long max_int = 1;

	for (int i = 0; i < dec_digits; i++) {
		scale *= 10;
	}
	for (int i = 0; i < int_digits; i++) {
		max_int *= 10;
	}

	if (!(v == v)) {         /* NaN */
		v = 0.0;
	}
	long x = lround(fabs(v) * (double)scale);

	if (x > max_int * scale - 1) {
		x = max_int * scale - 1;
	}
	bool neg = (v < 0.0) && (x != 0);

	if (!with_sign && neg) {   /* unsigned field: a negative value is printed as 0 */
		x = 0;
		neg = false;
	}

	if (with_sign) {
		buf[n++] = neg ? '-' : '+';
	}

	long ip = x / scale;
	long fp = x % scale;

	for (int i = int_digits - 1; i >= 0; i--) {
		buf[n + i] = (char)('0' + ip % 10);
		ip /= 10;
	}
	n += int_digits;
	buf[n++] = '.';
	for (int i = dec_digits - 1; i >= 0; i--) {
		buf[n + i] = (char)('0' + fp % 10);
		fp /= 10;
	}
	n += dec_digits;
	buf[n] = '\0';

	printk("%s", buf);
}

static void put_xyz(const char *label, float x, float y, float z,
		    int int_digits, int dec_digits, const char *unit)
{
	printk("%s x=", label); put_fixed(x, true, int_digits, dec_digits);
	printk(" y=");          put_fixed(y, true, int_digits, dec_digits);
	printk(" z=");          put_fixed(z, true, int_digits, dec_digits);
	printk(" %s\n", unit);
}

static void print_report(const struct telemetry *t, enum op_mode mode)
{
	const bool gps_ok = !(t->flags & FLAG_GPS_INVALID);
	const bool env_ok = !(t->flags & FLAG_SI7021_INVALID);
	const bool ldr_ok = !(t->flags & FLAG_LDR_INVALID);

	printk("\n===== %s MODE  t=%u ms  STATE=%s  FLAGS=%04X =====\n",
	       mode_name(mode), k_uptime_get_32(), state_names[t->state], t->flags);

	if (!t->imu.calibrated) {
		printk("IMU: calibration in progress, keep the board still\n");
	}

	put_xyz("ACC ", t->imu.ax, t->imu.ay, t->imu.az, 3, 2, "m/s2");
	put_xyz("GYR ", t->imu.gx, t->imu.gy, t->imu.gz, 4, 1, "deg/s");

	printk("ATT  roll=");  put_fixed(t->imu.roll, true, 3, 2);
	printk(" pitch=");     put_fixed(t->imu.pitch, true, 3, 2);
	printk(" yaw=");       put_fixed(t->imu.yaw, true, 3, 2);
	printk(" deg%s\n", (t->flags & FLAG_YAW_UNRELIABLE) ? "  (yaw unreliable)" : "");

	put_xyz("POS ", t->imu.x, t->imu.y, t->imu.z, 4, 2, "m");
	put_xyz("VEL ", t->imu.vx, t->imu.vy, t->imu.vz, 3, 2, "m/s");

	printk("GPS  fix=%u sats=%02u lat=", gps_ok ? 1U : 0U, (unsigned int)t->gps.sats);
	put_fixed(t->gps.lat, true, 2, 6);
	printk(" lon=");  put_fixed(t->gps.lon, true, 3, 6);
	printk(" alt=");  put_fixed(t->gps.alt, true, 5, 1);
	printk(" m  %s", gps_ok ? "(valid fix)" : "(no fix)");
	if (t->gps.time_valid) {
		printk("  UTC %02u:%02u:%02u", t->gps.hh, t->gps.mm, t->gps.ss);
	}
	printk("\n");

	printk("ENV  T=");  put_fixed(t->env.temp_c, true, 3, 1);
	printk(" C  RH=");  put_fixed(t->env.rh_percent, false, 3, 1);
	printk(" %%  %s\n", env_ok ? "(ok)" : "(Si7021 invalid)");

	printk("LDR  light=");  put_fixed(t->light.percent, false, 3, 1);
	printk(" %%  raw=%u  %s\n", (unsigned int)t->light.raw,
	       ldr_ok ? "(ok)" : "(invalid: saturated or out of calibration)");
}

/* ---------- 30 s statistics (NM4) ---------- */

static void put_stat(const char *label, const struct stats_result *r,
		     bool with_sign, int int_digits, const char *unit)
{
	printk("%s", label);
	if (r->n == 0) {
		printk("no valid sample\n");
		return;
	}
	printk("mean=");  put_fixed(r->mean, with_sign, int_digits, 1);
	printk(" min="); put_fixed(r->min, with_sign, int_digits, 1);
	printk(" max="); put_fixed(r->max, with_sign, int_digits, 1);
	printk(" %s\n", unit);
}

static void print_stats(void)
{
	struct stats_result r[STAT_COUNT];
	const int window_s = stats_get(r);

	printk("--- STATISTICS over the last %d s ---\n", window_s);
	put_stat("LIGHT ", &r[STAT_LIGHT], false, 3, "%");
	put_stat("TEMP  ", &r[STAT_TEMP],  true,  3, "C");
	put_stat("RH    ", &r[STAT_RH],    false, 3, "%");
	put_stat("|a|   ", &r[STAT_ACC],   false, 3, "m/s2");
	put_stat("|w|   ", &r[STAT_GYR],   false, 4, "deg/s");
}

/* ---------- SIMU frame ---------- */

static void send_raw(const char *s, int len)
{
	for (int i = 0; i < len; i++) {
		uart_poll_out(console_uart, (unsigned char)s[i]);
	}
}

/* ---------- LED ---------- */

static void update_led(enum op_mode mode, enum tracker_state state)
{
	switch (mode) {
	case MODE_TEST:
		rgb_led_set(RGB_BLUE);            /* TM4: blue whatever the state */
		break;
	case MODE_SIMU:
		rgb_led_set(RGB_MAGENTA);         /* SM7: dedicated colour, our choice */
		break;
	case MODE_NORMAL:
	default:
		/* NM6: green = IDLE, yellow = FLYING, red = PROBLEM */
		if (state == STATE_PROBLEM) {
			rgb_led_set(RGB_RED);
		} else if (state == STATE_FLYING) {
			rgb_led_set(RGB_YELLOW);
		} else {
			rgb_led_set(RGB_GREEN);
		}
		break;
	}
}

/* ---------- Thread loop ---------- */

static void output_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct telemetry t;
	char frame[SIMU_FRAME_BUFFER_SIZE];
	uint16_t seq = 0;                 /* wraps to 0 after 65535 (SEQ) */
	enum op_mode last_mode = (enum op_mode)-1;
	int ticks = 0;

	k_timer_start(&output_timer, K_MSEC(OUTPUT_TICK_MS), K_MSEC(OUTPUT_TICK_MS));

	while (1) {
		k_timer_status_sync(&output_timer);

		enum op_mode mode = mode_get();

		if (mode != last_mode) {
			last_mode = mode;
			ticks = 0;                /* first report immediately */
		}

		telemetry_snapshot(&t);
		update_led(mode, t.state);
		stats_add(&t);            /* NM4: the window fills up in every mode */

		switch (mode) {
		case MODE_SIMU: {
			int len = simu_frame_build(&t, seq, k_uptime_get_32(),
						   frame, sizeof(frame));
			if (len == SIMU_FRAME_LENGTH) {
				send_raw(frame, len);
				seq++;
			}
			/* Invalid frame: send nothing rather than a wrong frame */
			break;
		}
		case MODE_TEST:
			if (ticks % TEST_TICKS == 0) {
				print_report(&t, mode);
			}
			break;
		case MODE_NORMAL:
		default:
			if (ticks % NORMAL_TICKS == 0) {
				print_report(&t, mode);
			}
			if (ticks % STATS_TICKS == 0) {
				print_stats();    /* NM4: every 30 s */
			}
			break;
		}

		ticks++;
	}
}

int output_start(void)
{
	if (!device_is_ready(console_uart)) {
		return -ENODEV;
	}

	k_thread_create(&output_thread_data, output_stack,
			K_THREAD_STACK_SIZEOF(output_stack),
			output_thread, NULL, NULL, NULL,
			OUTPUT_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&output_thread_data, "output");

	return 0;
}
