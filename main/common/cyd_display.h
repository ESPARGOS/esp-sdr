#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CYD_TOUCH_NONE,
    CYD_TOUCH_TUNE_DOWN,
    CYD_TOUCH_TUNE_UP,
    CYD_TOUCH_OPEN_MENU,
    CYD_TOUCH_CLOSE_MENU,
    CYD_TOUCH_STEP_DOWN,
    CYD_TOUCH_STEP_UP,
    CYD_TOUCH_TOGGLE_AGC,
    CYD_TOUCH_GAIN_DOWN,
    CYD_TOUCH_GAIN_UP,
} cyd_touch_action_t;

void cyd_display_init(void);
void cyd_display_calibrate_if_needed(void);
void cyd_display_home(unsigned frequency_mhz, unsigned step_mhz, bool hardware_agc, unsigned gain_code);
void cyd_display_settings(unsigned step_mhz, bool hardware_agc, unsigned gain_code, unsigned gain_max);
void cyd_display_draw_spectrum(const uint8_t *bins, unsigned n);
void cyd_display_capture_error(void);
cyd_touch_action_t cyd_display_touch(void);
