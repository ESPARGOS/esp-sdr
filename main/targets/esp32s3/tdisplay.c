#include "tdisplay.h"

#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_lcd_io_i80.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "burst_serial.h"
#include "ring_capture.h"

/* While standalone, the snapshot engine takes only bank 2. Banks 0 and 1
 * are contiguous, DMA-capable and already excluded from the heap. Do not
 * dereference view after yielding to a host command: RING/SPEC/IQS may
 * overwrite all three banks. No LCD DMA can outlive the serial idle hook. */
_Static_assert(sizeof(analyser_view_t) <= 2 * RING_BANK_STRIDE, "LCD would overlap IQ");
static analyser_view_t *const view = (analyser_view_t *)RING_BANK_BASE;
static analyser_controls_t controls = {.mhz = 2442, .span = 80};
static esp_lcd_panel_io_handle_t io;
static esp_lcd_panel_handle_t panel;
static esp_err_t lcd_error;
static bool local, fresh;
static uint32_t frames, snapshots, failures;
static int64_t next_frame;

enum { POWER = 15, BACKLIGHT = 38, RD = 9, KEY0 = 0, KEY14 = 14 };

#define TRY(call) ESP_RETURN_ON_ERROR((call), "tdisplay", #call)

static esp_err_t lcd_init(void) {
    gpio_config_t pins = {
        .pin_bit_mask = (1ULL << POWER) | (1ULL << RD) | (1ULL << BACKLIGHT),
        .mode = GPIO_MODE_OUTPUT,
    };
    TRY(gpio_config(&pins));
    TRY(gpio_set_level(BACKLIGHT, 0));
    TRY(gpio_set_level(POWER, 1));
    TRY(gpio_set_level(RD, 1));
    pins.pin_bit_mask = (1ULL << KEY0) | (1ULL << KEY14);
    pins.mode = GPIO_MODE_INPUT;
    pins.pull_up_en = GPIO_PULLUP_ENABLE;
    TRY(gpio_config(&pins));
    vTaskDelay(pdMS_TO_TICKS(20));

    esp_lcd_i80_bus_handle_t bus;
    const esp_lcd_i80_bus_config_t bus_cfg = {
        .dc_gpio_num = 7, .wr_gpio_num = 8, .clk_src = LCD_CLK_SRC_DEFAULT,
        .data_gpio_nums = {39, 40, 41, 42, 45, 46, 47, 48},
        .bus_width = 8, .max_transfer_bytes = sizeof(view->pixels), .dma_burst_size = 16,
    };
    TRY(esp_lcd_new_i80_bus(&bus_cfg, &bus));
    const esp_lcd_panel_io_i80_config_t io_cfg = {
        .cs_gpio_num = 6, .pclk_hz = 10000000, .trans_queue_depth = 1,
        .lcd_cmd_bits = 8, .lcd_param_bits = 8, .dc_levels.dc_data_level = 1,
        .flags.swap_color_bytes = 1,
    };
    TRY(esp_lcd_new_panel_io_i80(bus, &io_cfg, &io));
    const esp_lcd_panel_dev_config_t dev = {
        .reset_gpio_num = 5, .bits_per_pixel = 16, .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
    };
    TRY(esp_lcd_new_panel_st7789(io, &dev, &panel));
    TRY(esp_lcd_panel_reset(panel));
    TRY(esp_lcd_panel_init(panel));
    vTaskDelay(pdMS_TO_TICKS(20)); /* 120 ms total after SLPOUT */

    /* ST7789V porch, power and gamma values for the 1.9-inch LCD, from
     * Xinyuan-LilyGO/LilyGo-Display-IDF main/display_s3.c. */
    static const struct { uint8_t cmd, len, data[14]; } init[] = {
        {0x3a, 1, {0x05}}, {0xb2, 5, {11, 11, 0, 0x33, 0x33}},
        {0xb7, 1, {0x75}}, {0xbb, 1, {0x28}}, {0xc0, 1, {0x2c}},
        {0xc2, 1, {1}}, {0xc3, 1, {0x1f}}, {0xc6, 1, {0x13}},
        {0xd0, 1, {0xa7}}, {0xd0, 2, {0xa4, 0xa1}}, {0xd6, 1, {0xa1}},
        {0xe0, 14, {0xf0, 5, 10, 6, 6, 3, 0x2b, 0x32, 0x43, 0x36, 0x11, 0x10, 0x2b, 0x32}},
        {0xe1, 14, {0xf0, 8, 12, 11, 9, 0x24, 0x2b, 0x22, 0x43, 0x38, 0x15, 0x16, 0x2f, 0x37}},
    };
    for (unsigned i = 0; i < sizeof(init) / sizeof(init[0]); i++)
        TRY(esp_lcd_panel_io_tx_param(io, init[i].cmd, init[i].data, init[i].len));
    TRY(esp_lcd_panel_invert_color(panel, true));
    TRY(esp_lcd_panel_swap_xy(panel, true));
    TRY(esp_lcd_panel_mirror(panel, false, true)); /* USB on the left */
    TRY(esp_lcd_panel_set_gap(panel, 0, 35));
    TRY(esp_lcd_panel_disp_on_off(panel, true));
    return ESP_OK;
}

static esp_err_t flush(int rows) {
    TRY(esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_W, rows, view->pixels));
    /* A synchronous NOP drains the i80 transaction queue before the next
     * snapshot, repaint or host command can reuse the framebuffer. */
    return esp_lcd_panel_io_tx_param(io, 0x00, NULL, 0);
}

void tdisplay_init(void) {
    /* A panel allocation failure must leave the original receiver usable. */
    lcd_error = lcd_init();
}

void tdisplay_idle(void) {
    if (lcd_error != ESP_OK) return;
    int64_t now = esp_timer_get_time();
    if (!local) {
        memset(view, 0, sizeof(*view));
        memset(controls.keys, 0, sizeof(controls.keys));
        local = true;
        controls.frozen = fresh = false;
        next_frame = now;
    }
    unsigned mhz = controls.mhz, span = controls.span;
    if (analyser_buttons(&controls, now / 1000, !gpio_get_level(KEY0), !gpio_get_level(KEY14))) {
        if (mhz != controls.mhz || span != controls.span) {
            memset(view, 0, sizeof(*view));
            fresh = false;
        }
        next_frame = now;
        if (controls.frozen) {
            analyser_draw(view, &controls, false, NULL);
            lcd_error = flush(LCD_H);
        }
    }
    if (controls.frozen) return;
    if (tdisplay_capture(controls.mhz, controls.span, view->bins)) {
        snapshots++;
        analyser_add(view, &controls);
        fresh = true;
    } else {
        failures++;
    }
    if (now < next_frame) return;
    next_frame = now + 66667; /* Capture repeatedly between 15 Hz LCD updates. */
    analyser_draw(view, &controls, fresh, fresh ? NULL : "RX ERR");
    lcd_error = flush(LCD_H);
    if (lcd_error == ESP_OK) {
        if (!frames) gpio_set_level(BACKLIGHT, 1);
        frames++;
    }
    fresh = false;
}

bool tdisplay_command(const char *line) {
    char h[160];
    if (!strcmp(line, "LCD?")) {
        int n = snprintf(h, sizeof(h), "LCD %d %u %u %u %u %u %u %u\n", (int)lcd_error, (unsigned)local,
                         controls.mhz, controls.span, (unsigned)controls.frozen,
                         (unsigned)frames, (unsigned)snapshots, (unsigned)failures);
        burst_serial_send(h, n);
        return true;
    }
    if (!strcmp(line, "LCDSHOT")) {
        if (!local || lcd_error != ESP_OK || !frames) {
            burst_serial_send("ERR lcd_idle\n", sizeof("ERR lcd_idle\n") - 1);
            return true;
        }
        const uint8_t *data = (const uint8_t *)view->pixels;
        uint32_t crc = esp_rom_crc32_le(0, data, sizeof(view->pixels));
        int n = snprintf(h, sizeof(h), "RGB565 %u %u %08x\n", LCD_W, LCD_H, (unsigned)crc);
        if (burst_serial_send(h, n)) burst_serial_send(data, sizeof(view->pixels));
        return true;
    }
    if (local) {
        if (lcd_error == ESP_OK) {
            analyser_draw(view, &controls, false, "HOST");
            lcd_error = flush(23);
        }
        local = false;
    }
    return false;
}
