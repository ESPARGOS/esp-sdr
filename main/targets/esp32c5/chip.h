#pragma once
#include "burst_phase.h"
#include "rx_tuning.h"
#define SRAM_OWNER_REG 0x60095004u
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x40830000)
#define BURST_ID       "C5SDR"
/* C5 ownership bit 1 covers an entire 128 KiB bank. */
SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump);
extern void adctrig(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
static inline __attribute__((always_inline)) bool stock_capture(unsigned n, unsigned divider) {
    /* The trigger happens inside the vendor adctrig(), after its own setup,
     * so CAPPHASE aligns the call, not the trigger itself. adctrig() is not
     * run with interrupts disabled: it can wait up to about 1 s if a capture
     * does not finish, past the interrupt watchdog. An RTOS tick that became
     * due during the wait therefore runs first, and FIXED offsets just after
     * the tick start a few microseconds late. */
    burst_phase_end();
    adctrig(n - 1, 0, 0, divider * 2, 0, 0, 0, 0, 0);
    return true; /* Common sentinel check detects incomplete stock captures. */
}
static bool frequency_valid(unsigned mhz) {
    return rx_frequency_valid(mhz);
}

#include "tuning.h"
