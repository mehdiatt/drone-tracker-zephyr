/*
 * Light sensor (LDR): ADC reading, calibration and validity.
 *
 * The LDR module is a voltage divider: its output voltage changes with the
 * light. Depending on the module, it goes UP or DOWN when the light increases
 * (on our circuit, it goes down). The calibration formula below works in both
 * directions: only the two measured constants change.
 */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>

#include "ldr.h"

/*
 * ---------- Calibration (SR5) ----------
 * Procedure (to redo if the circuit changes):
 *   1. TEST MODE, read the "raw" value printed on the LDR line;
 *   2. LDR fully covered (finger or opaque cap)  -> LDR_RAW_DARK;
 *   3. phone flashlight 5 cm from the LDR        -> LDR_RAW_BRIGHT;
 *   4. rebuild. 0 % = darkness, 100 % = flashlight at 5 cm.
 * Values measured on: 16/11/2026
 */
#define LDR_RAW_DARK            3200    
#define LDR_RAW_BRIGHT          570    

/* Average of 8 conversions: reduces the ADC noise (about ±10 counts) */
#define LDR_AVERAGE_SAMPLES     8

/*
 * Validity (flag 0x0004):
 *   - value stuck at 0 or 4095: saturation, or disconnected wire;
 *   - value clearly outside the calibrated range (more than 10 % of the span
 *     beyond darkness or bright light): unreliable measurement.
 */
#define LDR_SATURATION_MARGIN   20
#define LDR_OUT_OF_RANGE_PCT    10

#define ADC_MAX_12BIT           4095

/*
 * ADC configuration from Device Tree overlay.
 * The overlay must define zephyr,user and io-channels.
 */
static const struct adc_dt_spec adc_ch =
    ADC_DT_SPEC_GET(DT_PATH(zephyr_user));

static int16_t sample_buf;

static struct adc_sequence sequence = {
    .buffer = &sample_buf,
    .buffer_size = sizeof(sample_buf),
};

int ldr_init(void)
{
    int ret;

    if (!adc_is_ready_dt(&adc_ch)) {
        return -ENODEV;
    }

    ret = adc_channel_setup_dt(&adc_ch);
    if (ret < 0) {
        return ret;
    }

    ret = adc_sequence_init_dt(&adc_ch, &sequence);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

int ldr_read_raw(void)
{
    int ret;

    ret = adc_read_dt(&adc_ch, &sequence);

    if (ret < 0) {
        return ret;
    }

    return sample_buf;
}

int ldr_raw_to_percent(int raw)
{
    /*
     * (raw - dark) * 100 / (bright - dark): if the voltage drops with the
     * light, numerator and denominator are both negative, so the result stays
     * positive. It is then clamped to 0..100.
     */
    const int span = LDR_RAW_BRIGHT - LDR_RAW_DARK;

    if (span == 0) {
        return 0;
    }

    int percent = ((raw - LDR_RAW_DARK) * 100) / span;

    if (percent < 0) {
        return 0;
    }
    if (percent > 100) {
        return 100;
    }
    return percent;
}

int ldr_read(struct ldr_sample *out)
{
    long sum = 0;

    for (int i = 0; i < LDR_AVERAGE_SAMPLES; i++) {
        int raw = ldr_read_raw();

        if (raw < 0) {
            out->valid = false;
            return raw;
        }
        sum += raw;
    }

    const int raw = (int)(sum / LDR_AVERAGE_SAMPLES);
    const int span = LDR_RAW_BRIGHT - LDR_RAW_DARK;
    const int margin = (span < 0 ? -span : span) * LDR_OUT_OF_RANGE_PCT / 100;
    const int lo = (LDR_RAW_DARK < LDR_RAW_BRIGHT ? LDR_RAW_DARK : LDR_RAW_BRIGHT) - margin;
    const int hi = (LDR_RAW_DARK > LDR_RAW_BRIGHT ? LDR_RAW_DARK : LDR_RAW_BRIGHT) + margin;

    out->raw = (uint16_t)raw;

    /* Percentage with one decimal (same formula as ldr_raw_to_percent) */
    float percent = (span != 0) ? (float)(raw - LDR_RAW_DARK) * 100.0f / (float)span : 0.0f;

    out->percent = (percent <= 0.0f) ? 0.0f : (percent > 100.0f) ? 100.0f : percent;

    out->valid = raw > LDR_SATURATION_MARGIN &&
                 raw < ADC_MAX_12BIT - LDR_SATURATION_MARGIN &&
                 raw >= lo && raw <= hi;

    return 0;
}
