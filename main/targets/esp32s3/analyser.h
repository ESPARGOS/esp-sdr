#pragma once

#include <stdbool.h>
#include <stdint.h>

enum { LCD_W = 320, LCD_H = 170, LCD_FFT = 1024, LCD_BLOCKS = 12 };

typedef struct {
    uint32_t changed_ms, pressed_ms;
    bool raw, down, long_press;
} analyser_key_t;

typedef struct {
    unsigned mhz, span;
    bool frozen;
    analyser_key_t keys[2];
} analyser_controls_t;

typedef struct {
    uint16_t pixels[LCD_H][LCD_W];
    uint8_t bins[LCD_FFT], row[LCD_W], trace[LCD_W], peak[LCD_W];
    uint8_t strongest;
    unsigned strongest_khz, peak_khz;
    int peak_dbfs;
} analyser_view_t;

bool analyser_buttons(analyser_controls_t *c, uint32_t now_ms, bool left, bool right);
void analyser_add(analyser_view_t *v, const analyser_controls_t *c);
void analyser_draw(analyser_view_t *v, const analyser_controls_t *c, bool advance, const char *status);
