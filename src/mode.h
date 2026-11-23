
#ifndef MODE_H
#define MODE_H

/*
 * Centralised mode management:
 * TEST -> NORMAL -> SIMU -> TEST
 */

enum op_mode {
    MODE_TEST = 0,
    MODE_NORMAL,
    MODE_SIMU
};

/* Initialisation of button B1 */
int mode_button_init(void);

/* Reading and changing the current mode */
enum op_mode mode_get(void);
void mode_set(enum op_mode mode);
enum op_mode mode_next(void);

/* Mode name for the reports */
const char *mode_name(enum op_mode mode);

#endif
