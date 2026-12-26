/* Gap-free I/Q recorder for the ESP32-C5 (REC, USBTEST, MEM?). Protocol: docs/recorder.md. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned (*frequency_mhz)(void);
    void (*prepare)(unsigned saved[2]);        /* tune, gain, filters: as for a snapshot */
    void (*restore)(const unsigned saved[2]);
    /* One ordinary snapshot, for the noise floor and DC offset. */
    bool (*snapshot)(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed);
} recorder_hooks_t;

/* Call once at boot, after the Wi-Fi stack is up. Without PSRAM it only leaves REC unavailable. */
void recorder_init(const recorder_hooks_t *hooks);
bool recorder_available(void);
bool recorder_command(const char *line);
