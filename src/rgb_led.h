/*
 * RGB LED (common anode) on three GPIOs defined in the devicetree overlay.
 */

#ifndef RGB_LED_H
#define RGB_LED_H

enum rgb_color {
    RGB_OFF,
    RGB_RED,
    RGB_GREEN,
    RGB_BLUE,
    RGB_YELLOW,
    RGB_CYAN,
    RGB_MAGENTA,
    RGB_WHITE
};

/* Configures the three GPIOs, LED off. Returns 0 on success. */
int rgb_led_init(void);

/* Lights the LED in the given colour (combination of red, green and blue) */
void rgb_led_set(enum rgb_color color);

#endif