#include "analyser.h"

#include <stdio.h>
#include <string.h>

/* RGB565 in native byte order. All drawing is independent of the LCD driver. */
#define RGB(r, g, b) ((((r) & 248) << 8) | (((g) & 252) << 3) | ((b) >> 3))
enum {
    BG = RGB(4, 10, 22), BAR = RGB(11, 24, 42), GRID = RGB(27, 48, 67),
    TEXT = RGB(235, 248, 255), MUTE = RGB(148, 182, 203), CYAN = RGB(66, 235, 248),
    GOLD = RGB(255, 187, 69), GREEN = RGB(86, 239, 169),
    TOP = 23, BOTTOM = 77, WATER = 91, FOOT = 156
};

/* Five columns per glyph, low bit at the top. */
static const uint8_t glyphs[][5] = {
    ['0'] = {62,81,73,69,62}, ['1'] = {0,66,127,64,0}, ['2'] = {98,81,73,73,70},
    ['3'] = {34,65,73,73,54}, ['4'] = {24,20,18,127,16}, ['5'] = {39,69,69,69,57},
    ['6'] = {60,74,73,73,48}, ['7'] = {1,113,9,5,3}, ['8'] = {54,73,73,73,54},
    ['9'] = {6,73,73,41,30}, ['.'] = {0,96,96,0,0}, ['-'] = {8,8,8,8,8},
    ['+'] = {8,8,62,8,8}, ['A'] = {126,9,9,9,126}, ['B'] = {127,73,73,73,54},
    ['C'] = {62,65,65,65,34}, ['D'] = {127,65,65,34,28}, ['E'] = {127,73,73,73,65},
    ['F'] = {127,9,9,9,1}, ['G'] = {62,65,73,73,122}, ['H'] = {127,8,8,8,127},
    ['I'] = {0,65,127,65,0}, ['J'] = {32,64,65,63,1}, ['K'] = {127,8,20,34,65},
    ['L'] = {127,64,64,64,64}, ['M'] = {127,2,12,2,127}, ['N'] = {127,4,8,16,127},
    ['O'] = {62,65,65,65,62}, ['P'] = {127,9,9,9,6}, ['Q'] = {62,65,81,33,94},
    ['R'] = {127,9,25,41,70}, ['S'] = {70,73,73,73,49}, ['T'] = {1,1,127,1,1},
    ['U'] = {63,64,64,64,63}, ['V'] = {31,32,64,32,31}, ['W'] = {63,64,56,64,63},
    ['X'] = {99,20,8,20,99}, ['Y'] = {7,8,112,8,7}, ['Z'] = {97,81,73,69,67},
    ['d'] = {48,72,72,72,127}, ['z'] = {68,100,84,76,68}
};

static void label(analyser_view_t *v, int x, int y, const char *s, int scale, uint16_t color) {
    for (; *s && x + 5 * scale <= LCD_W; s++, x += 6 * scale) {
        unsigned char ch = *s;
        if (ch >= sizeof(glyphs) / sizeof(glyphs[0])) continue;
        for (int i = 0; i < 5 * scale; i++)
            for (int j = 0; j < 7 * scale; j++)
                if (glyphs[ch][i / scale] & (1u << (j / scale))) v->pixels[y + j][x + i] = color;
    }
}

bool analyser_buttons(analyser_controls_t *c, uint32_t now_ms, bool left, bool right) {
    bool changed = false;
    for (unsigned i = 0; i < 2; i++) {
        analyser_key_t *key = &c->keys[i];
        bool pressed = i ? right : left;
        if (key->raw != pressed) {
            key->raw = pressed;
            key->changed_ms = now_ms;
        }
        if (key->down != pressed && now_ms - key->changed_ms >= 25) {
            key->down = pressed;
            if (pressed) {
                key->pressed_ms = now_ms;
                key->long_press = false;
            } else if (!key->long_press) {
                if (i) c->mhz = c->mhz >= 2482 ? 2402 : c->mhz + 5;
                else c->mhz = c->mhz <= 2402 ? 2482 : c->mhz - 5;
                c->frozen = false;
                changed = true;
            }
        }
        if (key->down && pressed && !key->long_press && now_ms - key->pressed_ms >= 650) {
            key->long_press = true;
            if (i) c->frozen = !c->frozen;
            else {
                c->span = c->span == 80 ? 40 : c->span == 40 ? 16 : 80;
                c->frozen = false;
            }
            changed = true;
        }
    }
    return changed;
}

void analyser_add(analyser_view_t *v, const analyser_controls_t *c) {
    /* ESP-SDR captures I,-Q. Reverse the natural FFT bins around DC so RF
     * increases left to right. Keep narrow peaks when mapping 1024 -> 320. */
    for (unsigned i = 0; i < LCD_FFT; i++) {
        unsigned k = (LCD_FFT + LCD_FFT / 2 - i) % LCD_FFT;
        unsigned x = i * LCD_W / LCD_FFT;
        uint8_t code = v->bins[k];
        if (code > v->row[x]) v->row[x] = code;
        if (code > v->strongest) {
            v->strongest = code;
            v->strongest_khz = (c->mhz - c->span / 2) * 1000 +
                               (i * c->span * 1000 + LCD_FFT / 2) / LCD_FFT;
        }
    }
}

/* Full-scale IQ10 after the Q15 Hann FFT is 16384, or 168.58 half-dB steps. */
static int trace_y(int code) {
    int y = TOP + (169 - code) * (BOTTOM - TOP) / 80; /* 0 to -40 dBFS */
    return y < TOP ? TOP : y > BOTTOM ? BOTTOM : y;
}

static uint16_t waterfall(int code) {
    static const uint8_t colors[][3] = {
        {3, 6, 19}, {9, 20, 58}, {24, 46, 137}, {24, 113, 203},
        {29, 209, 226}, {118, 241, 154}, {255, 228, 86}, {255, 99, 47}, {255, 244, 222}
    };
    int t = (code - 49) * 128 / 100; /* -60 to -10 dBFS */
    t = t < 0 ? 0 : t > 127 ? 127 : t;
    const uint8_t *a = colors[t / 16], *b = colors[t / 16 + 1];
    int f = t % 16;
    return RGB((a[0] * (16 - f) + b[0] * f) / 16, (a[1] * (16 - f) + b[1] * f) / 16,
               (a[2] * (16 - f) + b[2] * f) / 16);
}

void analyser_draw(analyser_view_t *v, const analyser_controls_t *c, bool advance, const char *status) {
    if (advance) {
        memmove(v->pixels[WATER + 1], v->pixels[WATER], (FOOT - WATER - 1) * sizeof(v->pixels[0]));
        for (int x = 0; x < LCD_W; x++) {
            uint8_t code = v->row[x];
            v->pixels[WATER][x] = waterfall(code);
            v->trace[x] = code;
            v->peak[x] = code >= v->peak[x] ? code : v->peak[x] - 1;
            v->row[x] = 0;
        }
        v->peak_khz = v->strongest_khz;
        v->peak_dbfs = v->strongest / 2 - 84;
        v->strongest = 0;
        v->strongest_khz = 0;
    }
    for (int y = 0; y < WATER; y++)
        for (int x = 0; x < LCD_W; x++)
            v->pixels[y][x] = y < TOP || y > BOTTOM ? BAR : BG;
    char s[48];
    snprintf(s, sizeof(s), "%u", c->mhz);
    label(v, 5, 4, s, 2, TEXT);
    label(v, 56, 11, "MHz", 1, CYAN);
    snprintf(s, sizeof(s), "%u MHz", c->span);
    label(v, 88, 8, s, 1, TEXT);
    if (v->peak_khz) {
        unsigned f = (v->peak_khz + 50) / 100;
        snprintf(s, sizeof(s), "PK %u.%u  %d dBFS", f / 10, f % 10, v->peak_dbfs);
        label(v, 141, 8, s, 1, GOLD);
    }
    label(v, 278, 8, status ? status : c->frozen ? "HOLD" : "LIVE", 1,
          status || c->frozen ? GOLD : GREEN);
    int prev = trace_y(v->trace[0]);
    for (int x = 0; x < LCD_W; x++) {
        int cur = trace_y(v->trace[x]);
        for (int y = TOP; y <= BOTTOM; y++) {
            bool grid = x % 40 == 0 || (y - TOP) % 27 == 0;
            if (grid) v->pixels[y][x] = GRID;
            else if (y > cur) v->pixels[y][x] = RGB(5, 37, 58);
        }
        int pk = trace_y(v->peak[x]);
        if (pk < cur - 1) v->pixels[pk][x] = GOLD;
        for (int y = prev < cur ? prev : cur; y <= (prev > cur ? prev : cur); y++)
            v->pixels[y][x] = CYAN;
        prev = cur;
    }
    label(v, 3, TOP + 2, "0", 1, MUTE);
    label(v, 3, TOP + 29, "-20", 1, MUTE);
    for (int j = 0; j < 5; j++) {
        snprintf(s, sizeof(s), "%u", c->mhz - c->span / 2 + j * c->span / 4);
        label(v, j == 0 ? 2 : j == 4 ? 295 : j * 80 - 11, 81, s, 1, j == 2 ? CYAN : TEXT);
    }
    for (int y = FOOT; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++) v->pixels[y][x] = BAR;
    label(v, 5, 160, "0", 1, CYAN);
    label(v, 20, 160, "-5 MHz   HOLD SPAN", 1, TEXT);
    label(v, 163, 160, "14", 1, CYAN);
    label(v, 184, 160, c->frozen ? "+5 MHz   HOLD RESUME" : "+5 MHz   HOLD FREEZE", 1, TEXT);
}
