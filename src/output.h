/*
 * Output thread: the only thread that writes to the console (ST-LINK VCP).
 *   TEST   : readable report every 2 s, blue LED (TM1-TM6)
 *   NORMAL : readable report every 5 s, LED = tracker state (NM3, NM6)
 *   SIMU   : one SIMU frame every 100 ms, nothing else (SM1-SM7)
 */

#ifndef OUTPUT_H
#define OUTPUT_H

/* Time base of the thread: 100 ms = period of the SIMU frames (10 Hz) */
#define OUTPUT_TICK_MS        100
#define OUTPUT_TEST_PERIOD_MS 2000
#define OUTPUT_NORMAL_PERIOD_MS 5000

int output_start(void);

#endif /* OUTPUT_H */
