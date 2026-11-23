/*
 * 30 s sliding statistics (NM4).
 *
 * Principle: the window is split into one-second "buckets" (circular buffer
 * of 31 buckets: 30 complete seconds + the bucket being filled).
 * Each bucket keeps, for each quantity, the sum, the count, the min and the
 * max of its samples (10 samples, one every 100 ms). Every second, we move to
 * the next bucket and clear it: the oldest second thus leaves the window.
 *
 * Why buckets rather than keeping the last 300 samples?
 *   - memory: 31 buckets x 5 quantities x 16 bytes ~ 2.5 KB, instead of 6 KB;
 *   - computation: the report combines 31 buckets instead of 300 samples.
 * The price: the window slides by steps of one second (it covers between 30
 * and 31 s), which is more than enough for a report every 5 s.
 *
 * |a| and |w| are sampled at 10 Hz (not 50 Hz like the IMU): a very short
 * impact can therefore be underestimated in the max; the impact detection
 * itself runs at 50 Hz in the IMU thread (flag 0x0010).
 */

#include "stats.h"
#include "output.h"

#include <float.h>
#include <math.h>
#include <stdbool.h>

#define SAMPLES_PER_BUCKET  (1000 / OUTPUT_TICK_MS)   /* 10 samples per bucket */
#define NB_BUCKETS          (STATS_WINDOW_S + 1)      /* 30 complete seconds + current bucket */

struct accum {
	float sum;
	float min;
	float max;
	uint32_t n;
};

struct bucket {
	struct accum q[STAT_COUNT];
};

static struct bucket buckets[NB_BUCKETS];
static int current;          /* bucket being filled */
static int samples_in_bucket;
static int filled = 1;       /* number of buckets in use (1 to 31) */
static bool initialized;

static void accum_reset(struct accum *a)
{
	a->sum = 0.0f;
	a->min = FLT_MAX;
	a->max = -FLT_MAX;
	a->n = 0;
}

static void bucket_reset(struct bucket *b)
{
	for (int i = 0; i < STAT_COUNT; i++) {
		accum_reset(&b->q[i]);
	}
}

static void accum_add(struct accum *a, float v)
{
	a->sum += v;
	a->min = fminf(a->min, v);
	a->max = fmaxf(a->max, v);
	a->n++;
}

void stats_add(const struct telemetry *t)
{
	if (!initialized) {
		bucket_reset(&buckets[0]);
		initialized = true;
	}

	struct bucket *b = &buckets[current];

	/* Only valid samples enter the statistics */
	if (!(t->flags & FLAG_LDR_INVALID)) {
		accum_add(&b->q[STAT_LIGHT], t->light.percent);
	}
	if (!(t->flags & FLAG_SI7021_INVALID)) {
		accum_add(&b->q[STAT_TEMP], t->env.temp_c);
		accum_add(&b->q[STAT_RH], t->env.rh_percent);
	}
	if (!(t->flags & FLAG_IMU_INVALID)) {
		const struct imu_telemetry *m = &t->imu;

		accum_add(&b->q[STAT_ACC],
			  sqrtf(m->ax * m->ax + m->ay * m->ay + m->az * m->az));
		accum_add(&b->q[STAT_GYR],
			  sqrtf(m->gx * m->gx + m->gy * m->gy + m->gz * m->gz));
	}

	/* Bucket full (1 s): move to the next one and clear it */
	if (++samples_in_bucket >= SAMPLES_PER_BUCKET) {
		samples_in_bucket = 0;
		current = (current + 1) % NB_BUCKETS;
		bucket_reset(&buckets[current]);
		if (filled < NB_BUCKETS) {
			filled++;
		}
	}
}

int stats_get(struct stats_result out[STAT_COUNT])
{
	for (int q = 0; q < STAT_COUNT; q++) {
		struct accum total;

		accum_reset(&total);

		/* Buckets not used yet are skipped (filled) */
		for (int k = 0; k < filled; k++) {
			const struct accum *a =
				&buckets[(current - k + NB_BUCKETS) % NB_BUCKETS].q[q];

			if (a->n == 0) {
				continue;
			}
			total.sum += a->sum;
			total.min = fminf(total.min, a->min);
			total.max = fmaxf(total.max, a->max);
			total.n += a->n;
		}

		out[q].n = total.n;
		if (total.n > 0) {
			out[q].mean = total.sum / (float)total.n;
			out[q].min = total.min;
			out[q].max = total.max;
		} else {
			out[q].mean = out[q].min = out[q].max = 0.0f;
		}
	}

	/* Complete seconds covered (the current bucket is not counted) */
	return filled - 1;
}
