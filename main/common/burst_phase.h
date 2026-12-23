#pragma once
/* Capture start phase: CAPPHASE OFF | FIXED <us> | RANDOM (issue #27).
 *
 * Commands are read once per 1 ms RTOS tick, so with OFF every snapshot
 * starts at the same, unknown phase of the board's clock, and a signal with
 * a whole-millisecond period lands at the same sample in every burst.
 * FIXED and RANDOM instead start the capture at a chosen or random offset
 * on a 1 ms grid of the microsecond timer (times that are multiples of
 * 1000 us), which runs from the same crystal as the tick.
 *
 * Only CAP/CAP16/CAP20 and each RXRUN repeat are aligned: the command
 * handler arms the next capture (burst_phase_arm) and disarms it afterwards,
 * so SPEC and other internal acquisitions never wait.
 *
 * Each backend calls burst_phase_begin() immediately before the fixed
 * register sequence that triggers the capture, and burst_phase_end() right
 * after the trigger write, both inside one small IRAM_ATTR function: after a
 * retune or other commands, code in flash is often not cached, and loading
 * it between the wait and the trigger would make the capture late. begin() waits with interrupts enabled until
 * shortly before the target, then enters a critical section and spins to
 * the exact microsecond, so neither task scheduling nor interrupts can shift
 * the start. Backends that already hold a critical section around the
 * trigger call burst_phase_prepare() before entering it, so the long part of
 * the wait never runs with interrupts disabled. If the target is missed (an
 * interrupt or task took longer than the guard time), the next grid point is
 * used, so a FIXED offset is never applied late.
 *
 * Include this header in one translation unit only (the receiver). Host
 * builds compile the command parser; the timing parts need ESP_PLATFORM, or
 * BURST_PHASE_NOW()/BURST_PHASE_RANDOM() supplied by a test. */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BURST_PHASE_PERIOD_US 1000u
/* The coarse wait stops this long before the target; the rest is spun with
 * interrupts disabled. */
#define BURST_PHASE_GUARD_US 20
/* A target is never chosen closer than this to the current time. */
#define BURST_PHASE_LEAD_US 30

typedef enum { BURST_PHASE_OFF, BURST_PHASE_FIXED, BURST_PHASE_RANDOM } burst_phase_mode_t;

static struct {
    burst_phase_mode_t mode;
    unsigned offset_us;
    bool armed, prepared, active;
    int64_t target;
} burst_phase;

/* Smallest t >= now + BURST_PHASE_LEAD_US with t mod 1000 == offset. */
static inline int64_t burst_phase_next(int64_t now, unsigned offset) {
    int64_t earliest = now + BURST_PHASE_LEAD_US;
    int64_t t = earliest - earliest % BURST_PHASE_PERIOD_US + offset;
    return t < earliest ? t + BURST_PHASE_PERIOD_US : t;
}

/* CAPPHASE? / CAPPHASE OFF|RANDOM|FIXED <0-999>. Returns true if the line
 * was a CAPPHASE command and writes the one-line answer. */
static bool burst_phase_command(const char *line, char *answer, size_t size) {
    unsigned offset = 0, digits = 0;
    if (!strncmp(line, "CAPPHASE FIXED ", 15))
        while (digits < 4 && line[15 + digits] >= '0' && line[15 + digits] <= '9')
            offset = offset * 10 + (unsigned)(line[15 + digits++] - '0');
    if (strcmp(line, "CAPPHASE?") && strcmp(line, "CAPPHASE") && strncmp(line, "CAPPHASE ", 9)) return false;
    if (!strcmp(line, "CAPPHASE?")) {
        if (burst_phase.mode == BURST_PHASE_FIXED)
            snprintf(answer, size, "CAPPHASE FIXED %u\n", burst_phase.offset_us);
        else
            snprintf(answer, size, "CAPPHASE %s\n", burst_phase.mode == BURST_PHASE_RANDOM ? "RANDOM" : "OFF");
    } else if (!strcmp(line, "CAPPHASE OFF")) {
        burst_phase.mode = BURST_PHASE_OFF;
        snprintf(answer, size, "OK\n");
    } else if (!strcmp(line, "CAPPHASE RANDOM")) {
        burst_phase.mode = BURST_PHASE_RANDOM;
        snprintf(answer, size, "OK\n");
    } else if (digits >= 1 && digits <= 3 && !line[15 + digits]) {
        burst_phase.mode = BURST_PHASE_FIXED;
        burst_phase.offset_us = offset;
        snprintf(answer, size, "OK\n");
    } else {
        snprintf(answer, size, "ERR capphase_args\n");
    }
    return true;
}

/* The command handler arms exactly the next capture and disarms it after the
 * capture returns, also when the backend rejected it before the trigger. */
static inline void burst_phase_arm(void) {
    burst_phase.armed = burst_phase.mode != BURST_PHASE_OFF;
    burst_phase.prepared = false;
}
static inline void burst_phase_disarm(void) {
    burst_phase.armed = false;
    burst_phase.prepared = false;
}

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define BURST_PHASE_NOW() esp_timer_get_time()
#define BURST_PHASE_RANDOM() esp_random()
static portMUX_TYPE burst_phase_mux = portMUX_INITIALIZER_UNLOCKED;
#define BURST_PHASE_LOCK() taskENTER_CRITICAL(&burst_phase_mux)
#define BURST_PHASE_UNLOCK() taskEXIT_CRITICAL(&burst_phase_mux)
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR /* host builds */
#endif
#endif

#if !defined(ESP_PLATFORM) && defined(BURST_PHASE_NOW)
#ifndef BURST_PHASE_LOCK
#define BURST_PHASE_LOCK() ((void)0)
#define BURST_PHASE_UNLOCK() ((void)0)
#endif
#endif

#if defined(BURST_PHASE_NOW)
/* Choose the target and wait, interrupts enabled, until shortly before it. */
static inline __attribute__((always_inline)) void burst_phase_prepare(void) {
    if (!burst_phase.armed || burst_phase.prepared) return;
    unsigned offset = burst_phase.mode == BURST_PHASE_FIXED ? burst_phase.offset_us
                                                            : BURST_PHASE_RANDOM() % BURST_PHASE_PERIOD_US;
    burst_phase.target = burst_phase_next(BURST_PHASE_NOW(), offset);
    while (BURST_PHASE_NOW() < burst_phase.target - BURST_PHASE_GUARD_US) {}
    burst_phase.prepared = true;
}

/* Call immediately before the trigger sequence; interrupts stay disabled
 * until burst_phase_end(). */
static inline __attribute__((always_inline)) void burst_phase_begin(void) {
    if (!burst_phase.armed) return;
    burst_phase_prepare();
    BURST_PHASE_LOCK();
    burst_phase.active = true;
    /* Missed (e.g. a long interrupt during the coarse wait): keep the phase,
     * take the next grid point. */
    while (BURST_PHASE_NOW() >= burst_phase.target) burst_phase.target += BURST_PHASE_PERIOD_US;
    while (BURST_PHASE_NOW() < burst_phase.target) {}
}

/* Call right after the trigger write. Safe to call when begin() did nothing. */
static inline __attribute__((always_inline)) void burst_phase_end(void) {
    if (!burst_phase.active) return;
    burst_phase.active = false;
    BURST_PHASE_UNLOCK();
    burst_phase_disarm();
}
#else
static inline void burst_phase_prepare(void) {}
static inline void burst_phase_begin(void) {}
static inline void burst_phase_end(void) {}
#endif
