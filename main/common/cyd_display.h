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
    CYD_TOUCH_FFT_DOWN,
    CYD_TOUCH_FFT_UP,
    CYD_TOUCH_RATE_DOWN,
    CYD_TOUCH_RATE_UP,
    CYD_TOUCH_WATERFALL_TOGGLE,
    CYD_TOUCH_RANGE_DOWN,
    CYD_TOUCH_RANGE_UP,
    CYD_TOUCH_TOGGLE_AGC,
    CYD_TOUCH_GAIN_DOWN,
    CYD_TOUCH_GAIN_UP,
    CYD_TOUCH_RESET_DEFAULTS,
    CYD_TOUCH_RESET_CANCEL,
} cyd_touch_action_t;

void cyd_display_init(void);
void cyd_display_calibrate_if_needed(void);
void cyd_display_home(unsigned frequency_mhz, unsigned step_mhz, unsigned fft_size, unsigned rate_mhz,
                      unsigned dynamic_range_db, bool hardware_agc, unsigned gain_code);
void cyd_display_settings(unsigned step_mhz, unsigned fft_size, unsigned rate_mhz, bool waterfall,
                          unsigned dynamic_range_db, bool hardware_agc, unsigned gain_code, unsigned gain_max);
void cyd_display_draw_spectrum(const uint8_t *bins, unsigned n, unsigned dynamic_range_db, bool waterfall);
void cyd_display_capture_error(void);
cyd_touch_action_t cyd_display_touch(void);
