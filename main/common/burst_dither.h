#pragma once
/* Random capture start within one RTOS tick (issue #27).
 *
 * burst_serial_serve() polls for commands once per FreeRTOS tick (1 ms), and
 * RXRUN waits one tick between repeats. A capture therefore starts a fixed
 * time after a tick edge, so the sub-tick phase of every burst is locked to
 * the board's clock. Any signal whose period is a whole number of
 * milliseconds (LTE sync every 5 ms, for example) then lands at the same
 * sample in every burst, and if it straddles a burst edge it is missed in
 * all of them. Waiting a uniformly random 0 .. tick-1 µs before triggering
 * spreads the start phase evenly over the tick.
 *
 * Host tests define BURST_DITHER_HOST_HOOK and provide their own
 * burst_capture_dither(); other host builds get a no-op. */

#if defined(ESP_PLATFORM)
#include <stdint.h>
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

static inline void burst_capture_dither(void) {
#if CONFIG_ESP_SDR_CAPTURE_DITHER
    const uint32_t tick_us = 1000000u / configTICK_RATE_HZ;
    esp_rom_delay_us(esp_random() % tick_us);
#endif
}
#elif !defined(BURST_DITHER_HOST_HOOK)
static inline void burst_capture_dither(void) {}
#endif
