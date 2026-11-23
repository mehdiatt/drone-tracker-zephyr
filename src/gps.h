/*
 * GPS (PA6H) on USART1: NMEA reception by UART interrupt and GGA parsing.
 */

#ifndef GPS_H
#define GPS_H

#include <zephyr/kernel.h>

/* Configures the UART interrupt and starts the GPS thread */
int gps_init(void);

#endif /* GPS_H */
