/*
 * Light sensor (LDR) on ADC1 channel 5 (A0), 12-bit resolution.
 */

#ifndef LDR_H
#define LDR_H

#include <stdbool.h>
#include <stdint.h>

/* One complete LDR measurement */
struct ldr_sample {
	uint16_t raw;          /* average of the ADC reads, 0..4095 */
	float percent;         /* calibrated light, 0..100 % */
	bool valid;            /* false on ADC error, saturation or out of calibration */
};

/* Initialisation of the LDR sensor */
int ldr_init(void);

/* Raw ADC read (a single conversion) */
int ldr_read_raw(void);

/* Conversion to a brightness percentage (with the calibration in ldr.c) */
int ldr_raw_to_percent(int raw);

/*
 * Complete measurement: average of several conversions, calibrated
 * percentage and validity. Returns 0 if the ADC answered, a negative error
 * otherwise.
 */
int ldr_read(struct ldr_sample *out);

#endif /* LDR_H */
