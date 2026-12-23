#include "cyd_display.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <stdio.h>
#include <string.h>

#define DISPLAY_WIDTH  320
#define DISPLAY_HEIGHT 240
#define PLOT_ROWS      6
#define TOUCH_CLK_PIN  25
#define TOUCH_MOSI_PIN 32
#define TOUCH_MISO_PIN 39
#define TOUCH_CS_PIN   33
#define TOUCH_IRQ_PIN  36
#define PLOT_X         12
#define PLOT_Y         104
#define PLOT_WIDTH     296
#define PLOT_HEIGHT    116

#define COLOR_BLACK  0x0000
#define COLOR_WHITE  0xffff
#define COLOR_CYAN   0x07ff
#define COLOR_GREEN  0x07e0
#define COLOR_GRID   0x4208

static spi_device_handle_t display;
static DMA_ATTR uint8_t row[DISPLAY_WIDTH * 2];
static DMA_ATTR uint8_t plot_transfer[PLOT_WIDTH * PLOT_ROWS * 2] __attribute__((aligned(4)));
static bool settings_open;
static bool touch_down;
static bool capture_error_shown;
static float touch_cal[6];
static bool touch_calibrated;

static void transmit(const void *data, size_t size) {
    spi_transaction_t transaction = {.length = size * 8};
    if (size <= sizeof(transaction.tx_data)) {
        transaction.flags = SPI_TRANS_USE_TXDATA;
        memcpy(transaction.tx_data, data, size);
    } else {
        if (size > sizeof(plot_transfer)) ESP_ERROR_CHECK(ESP_ERR_INVALID_SIZE);
        if (data != plot_transfer) memcpy(plot_transfer, data, size);
        transaction.tx_buffer = plot_transfer;
    }
    ESP_ERROR_CHECK(spi_device_transmit(display, &transaction));
}

static void select_display(void) {
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_CS_PIN, 0));
}

static void deselect_display(void) {
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_CS_PIN, 1));
}

static void command(uint8_t value) {
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_DC_PIN, 0));
    transmit(&value, 1);
}

static void data(const uint8_t *bytes, size_t size) {
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_DC_PIN, 1));
    transmit(bytes, size);
}

static void write_register_selected(uint8_t reg, const uint8_t *values, size_t count) {
    command(reg);
    if (count) data(values, count);
}

static void write_register(uint8_t reg, const uint8_t *values, size_t count) {
    select_display();
    write_register_selected(reg, values, count);
    deselect_display();
}

static void write_command(uint8_t reg) {
    select_display();
    command(reg);
    deselect_display();
}

static uint64_t gpio_mask(int pin) {
    return pin < 0 ? 0 : 1ULL << (unsigned)pin;
}

static void set_window(unsigned x0, unsigned y0, unsigned x1, unsigned y1) {
    uint8_t columns[] = {x0 >> 8, x0, x1 >> 8, x1};
    uint8_t rows[] = {y0 >> 8, y0, y1 >> 8, y1};
    select_display();
    write_register_selected(0x2a, columns, sizeof(columns));
    write_register_selected(0x2b, rows, sizeof(rows));
    command(0x2c);
}

static void fill_rect(unsigned x, unsigned y, unsigned width, unsigned height, uint16_t color) {
    if (!width || !height || x >= DISPLAY_WIDTH || y >= DISPLAY_HEIGHT) return;
    if (width > DISPLAY_WIDTH - x) width = DISPLAY_WIDTH - x;
    if (height > DISPLAY_HEIGHT - y) height = DISPLAY_HEIGHT - y;
    for (unsigned j = 0; j < width; j++) {
        row[2 * j] = color >> 8;
        row[2 * j + 1] = color;
    }
    set_window(x, y, x + width - 1, y + height - 1);
    for (unsigned j = 0; j < height; j++) data(row, width * 2);
    deselect_display();
}

static const uint8_t *glyph(char c) {
    static const uint8_t font[96][5] = {
        ['-'-32] = {0x08, 0x08, 0x08, 0x08, 0x08},
        ['.'-32] = {0x00, 0x60, 0x60, 0x00, 0x00},
        [':'-32] = {0x00, 0x36, 0x36, 0x00, 0x00},
        ['+'-32] = {0x08, 0x08, 0x3e, 0x08, 0x08},
        ['/'-32] = {0x20, 0x10, 0x08, 0x04, 0x02},
        ['0'-32] = {0x3e, 0x51, 0x49, 0x45, 0x3e},
        ['1'-32] = {0x00, 0x42, 0x7f, 0x40, 0x00},
        ['2'-32] = {0x42, 0x61, 0x51, 0x49, 0x46},
        ['3'-32] = {0x21, 0x41, 0x45, 0x4b, 0x31},
        ['4'-32] = {0x18, 0x14, 0x12, 0x7f, 0x10},
        ['5'-32] = {0x27, 0x45, 0x45, 0x45, 0x39},
        ['6'-32] = {0x3c, 0x4a, 0x49, 0x49, 0x30},
        ['7'-32] = {0x01, 0x71, 0x09, 0x05, 0x03},
        ['8'-32] = {0x36, 0x49, 0x49, 0x49, 0x36},
        ['9'-32] = {0x06, 0x49, 0x49, 0x29, 0x1e},
        ['A'-32] = {0x7e, 0x11, 0x11, 0x11, 0x7e},
        ['B'-32] = {0x7f, 0x49, 0x49, 0x49, 0x36},
        ['C'-32] = {0x3e, 0x41, 0x41, 0x41, 0x22},
        ['D'-32] = {0x7f, 0x41, 0x41, 0x22, 0x1c},
        ['E'-32] = {0x7f, 0x49, 0x49, 0x49, 0x41},
        ['F'-32] = {0x7f, 0x09, 0x09, 0x09, 0x01},
        ['G'-32] = {0x3e, 0x41, 0x49, 0x49, 0x7a},
        ['H'-32] = {0x7f, 0x08, 0x08, 0x08, 0x7f},
        ['I'-32] = {0x00, 0x41, 0x7f, 0x41, 0x00},
        ['J'-32] = {0x20, 0x40, 0x41, 0x3f, 0x01},
        ['K'-32] = {0x7f, 0x08, 0x14, 0x22, 0x41},
        ['L'-32] = {0x7f, 0x40, 0x40, 0x40, 0x40},
        ['M'-32] = {0x7f, 0x02, 0x0c, 0x02, 0x7f},
        ['N'-32] = {0x7f, 0x04, 0x08, 0x10, 0x7f},
        ['O'-32] = {0x3e, 0x41, 0x41, 0x41, 0x3e},
        ['P'-32] = {0x7f, 0x09, 0x09, 0x09, 0x06},
        ['Q'-32] = {0x3e, 0x41, 0x51, 0x21, 0x5e},
        ['R'-32] = {0x7f, 0x09, 0x19, 0x29, 0x46},
        ['S'-32] = {0x46, 0x49, 0x49, 0x49, 0x31},
        ['T'-32] = {0x01, 0x01, 0x7f, 0x01, 0x01},
        ['U'-32] = {0x3f, 0x40, 0x40, 0x40, 0x3f},
        ['V'-32] = {0x1f, 0x20, 0x40, 0x20, 0x1f},
        ['W'-32] = {0x3f, 0x40, 0x38, 0x40, 0x3f},
        ['X'-32] = {0x63, 0x14, 0x08, 0x14, 0x63},
        ['Y'-32] = {0x07, 0x08, 0x70, 0x08, 0x07},
        ['Z'-32] = {0x61, 0x51, 0x49, 0x45, 0x43},
    };
    if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
    unsigned index = (unsigned char)c;
    if (index < 32 || index > 127) index = '?';
    return font[index - 32];
}

static void draw_text(unsigned x, unsigned y, const char *text, uint16_t color) {
    size_t length = strlen(text);
    unsigned width = length * 6;
    if (!length || x >= DISPLAY_WIDTH || width > DISPLAY_WIDTH - x || y + 7 > DISPLAY_HEIGHT) return;
    for (unsigned gy = 0; gy < 7; gy++) {
        for (size_t cx = 0; cx < length; cx++) {
            const uint8_t *bits = glyph(text[cx]);
            for (unsigned gx = 0; gx < 6; gx++) {
                bool lit = gx < 5 && (bits[gx] & (1u << gy));
                uint16_t pixel = lit ? color : COLOR_BLACK;
                unsigned at = ((unsigned)cx * 6 + gx) * 2;
                row[at] = pixel >> 8;
                row[at + 1] = pixel;
            }
        }
        set_window(x, y + gy, x + width - 1, y + gy);
        data(row, width * 2);
        deselect_display();
    }
    if (width < DISPLAY_WIDTH - x) fill_rect(x + width, y, DISPLAY_WIDTH - x - width, 7, COLOR_BLACK);
}

static void draw_grid(void) {
    fill_rect(PLOT_X, PLOT_Y, PLOT_WIDTH, PLOT_HEIGHT, COLOR_BLACK);
    for (unsigned y = 0; y < PLOT_HEIGHT; y += 29)
        fill_rect(PLOT_X, PLOT_Y + y, PLOT_WIDTH, 1, COLOR_GRID);
    for (unsigned x = 0; x < PLOT_WIDTH; x += PLOT_WIDTH / 4)
        fill_rect(PLOT_X + x, PLOT_Y, 1, PLOT_HEIGHT, COLOR_GRID);
}

static void draw_home(unsigned frequency_mhz, unsigned step_mhz, bool hardware_agc, unsigned gain_code) {
    char text[40];
    fill_rect(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, COLOR_BLACK);
    draw_text(12, 8, "ESP-SDR", COLOR_CYAN);
    snprintf(text, sizeof(text), "%u MHZ", frequency_mhz);
    draw_text(12, 28, text, COLOR_WHITE);
    if (hardware_agc)
        snprintf(text, sizeof(text), "AGC AUTO");
    else
        snprintf(text, sizeof(text), "GAIN %u", gain_code);
    draw_text(12, 48, text, COLOR_WHITE);
    snprintf(text, sizeof(text), "STEP %u MHZ", step_mhz);
    draw_text(160, 48, text, COLOR_WHITE);
    draw_grid();
    draw_text(12, 222, "- TUNE", COLOR_CYAN);
    draw_text(132, 222, "SETTINGS", COLOR_WHITE);
    draw_text(254, 222, "TUNE +", COLOR_CYAN);
}

static void draw_settings(unsigned step_mhz, bool hardware_agc, unsigned gain_code, unsigned gain_max) {
    char text[40];
    fill_rect(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, COLOR_BLACK);
    draw_text(12, 12, "SETTINGS", COLOR_CYAN);
    snprintf(text, sizeof(text), "STEP - %u MHZ +", step_mhz);
    draw_text(12, 54, text, COLOR_WHITE);
    snprintf(text, sizeof(text), "GAIN %s", hardware_agc ? "AUTO" : "MANUAL");
    draw_text(12, 96, text, COLOR_WHITE);
    snprintf(text, sizeof(text), "GAIN - %u / %u +", gain_code, gain_max);
    draw_text(12, 138, text, hardware_agc ? COLOR_GRID : COLOR_WHITE);
    draw_text(12, 204, "BACK", COLOR_CYAN);
}

static unsigned touch_value(uint8_t command) {
    for (int bit = 7; bit >= 0; bit--) {
        ESP_ERROR_CHECK(gpio_set_level(TOUCH_MOSI_PIN, (command >> bit) & 1));
        ESP_ERROR_CHECK(gpio_set_level(TOUCH_CLK_PIN, 1));
        esp_rom_delay_us(2);
        ESP_ERROR_CHECK(gpio_set_level(TOUCH_CLK_PIN, 0));
        esp_rom_delay_us(2);
    }
    unsigned value = 0;
    for (unsigned bit = 0; bit < 16; bit++) {
        ESP_ERROR_CHECK(gpio_set_level(TOUCH_CLK_PIN, 1));
        esp_rom_delay_us(2);
        ESP_ERROR_CHECK(gpio_set_level(TOUCH_CLK_PIN, 0));
        esp_rom_delay_us(2);
        value = (value << 1) | (unsigned)gpio_get_level(TOUCH_MISO_PIN);
    }
    return value >> 3;
}

static void sort_samples(unsigned samples[9]) {
    for (unsigned j = 1; j < 9; j++) {
        unsigned value = samples[j], k = j;
        while (k && samples[k - 1] > value) {
            samples[k] = samples[k - 1];
            k--;
        }
        samples[k] = value;
    }
}

static bool read_touch_raw(unsigned *raw_x, unsigned *raw_y) {
    if (gpio_get_level(TOUCH_IRQ_PIN)) return false;
    unsigned xs[9], ys[9];
    ESP_ERROR_CHECK(gpio_set_level(TOUCH_CS_PIN, 0));
    touch_value(0xd0);
    for (unsigned j = 0; j < 9; j++) {
        xs[j] = touch_value(0xd0);
        ys[j] = touch_value(0x90);
    }
    ESP_ERROR_CHECK(gpio_set_level(TOUCH_CS_PIN, 1));
    esp_rom_delay_us(100);
    if (gpio_get_level(TOUCH_IRQ_PIN)) return false;
    sort_samples(xs);
    sort_samples(ys);
    *raw_x = (xs[2] + xs[3] + xs[4] + xs[5] + xs[6]) / 5;
    *raw_y = (ys[2] + ys[3] + ys[4] + ys[5] + ys[6]) / 5;
    return true;
}

static bool read_touch(unsigned *x, unsigned *y) {
    unsigned raw_x, raw_y;
    if (!touch_calibrated || !read_touch_raw(&raw_x, &raw_y)) return false;
    float mapped_x = touch_cal[0] * raw_x + touch_cal[1] * raw_y + touch_cal[2];
    float mapped_y = touch_cal[3] * raw_x + touch_cal[4] * raw_y + touch_cal[5];
    *x = mapped_x < 0 ? 0 : mapped_x >= DISPLAY_WIDTH ? DISPLAY_WIDTH - 1 : (unsigned)mapped_x;
    *y = mapped_y < 0 ? 0 : mapped_y >= DISPLAY_HEIGHT ? DISPLAY_HEIGHT - 1 : (unsigned)mapped_y;
    return true;
}

static void wait_touch_release(void) {
    while (!gpio_get_level(TOUCH_IRQ_PIN)) vTaskDelay(pdMS_TO_TICKS(10));
}

static bool calibrate_touch(void) {
    const unsigned px[3] = {20, DISPLAY_WIDTH - 20, DISPLAY_WIDTH / 2};
    const unsigned py[3] = {20, DISPLAY_HEIGHT / 2, DISPLAY_HEIGHT - 20};
    unsigned rx[3], ry[3];
    for (unsigned point = 0; point < 3; point++) {
        fill_rect(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, COLOR_BLACK);
        char prompt[24];
        snprintf(prompt, sizeof(prompt), "TOUCH CROSS %u/3", point + 1);
        draw_text(12, 12, prompt, COLOR_WHITE);
        fill_rect(px[point] - 10, py[point], 21, 1, COLOR_CYAN);
        fill_rect(px[point], py[point] - 10, 1, 21, COLOR_CYAN);
        wait_touch_release();
        while (!read_touch_raw(&rx[point], &ry[point])) vTaskDelay(pdMS_TO_TICKS(10));
        wait_touch_release();
    }

    float det = (float)((int)rx[0] - (int)rx[2]) * ((int)ry[1] - (int)ry[2]) -
                (float)((int)rx[1] - (int)rx[2]) * ((int)ry[0] - (int)ry[2]);
    if (det > -1000.0f && det < 1000.0f) return false;
    const unsigned *screen[2] = {px, py};
    for (unsigned axis = 0; axis < 2; axis++) {
        float *coeff = touch_cal + axis * 3;
        coeff[0] = ((float)((int)screen[axis][0] - (int)screen[axis][2]) *
                        ((int)ry[1] - (int)ry[2]) -
                    (float)((int)screen[axis][1] - (int)screen[axis][2]) *
                        ((int)ry[0] - (int)ry[2])) /
                   det;
        coeff[1] = ((float)((int)rx[0] - (int)rx[2]) *
                        ((int)screen[axis][1] - (int)screen[axis][2]) -
                    (float)((int)rx[1] - (int)rx[2]) *
                        ((int)screen[axis][0] - (int)screen[axis][2])) /
                   det;
        coeff[2] = (float)screen[axis][0] - coeff[0] * rx[0] - coeff[1] * ry[0];
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open("cyd", NVS_READWRITE, &handle);
    if (err != ESP_OK) ESP_ERROR_CHECK(err);
    err = nvs_set_blob(handle, "touch_cal", touch_cal, sizeof(touch_cal));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) ESP_ERROR_CHECK(err);
    touch_calibrated = true;
    return true;
}

void cyd_display_calibrate_if_needed(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open("cyd", NVS_READONLY, &handle);
    if (err == ESP_OK) {
        size_t size = sizeof(touch_cal);
        err = nvs_get_blob(handle, "touch_cal", touch_cal, &size);
        nvs_close(handle);
        if (err == ESP_OK && size == sizeof(touch_cal)) {
            touch_calibrated = true;
            if (gpio_get_level(TOUCH_IRQ_PIN)) return;
        } else if (err != ESP_ERR_NVS_NOT_FOUND && err != ESP_ERR_NVS_INVALID_LENGTH) {
            ESP_ERROR_CHECK(err);
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_ERROR_CHECK(err);
    }
    while (!calibrate_touch()) {
        fill_rect(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, COLOR_BLACK);
        draw_text(12, 12, "CALIBRATION FAILED", COLOR_CYAN);
        draw_text(12, 30, "TOUCH THE CROSSES", COLOR_WHITE);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

cyd_touch_action_t cyd_display_touch(void) {
    if (gpio_get_level(TOUCH_IRQ_PIN)) {
        touch_down = false;
        return CYD_TOUCH_NONE;
    }
    if (touch_down) return CYD_TOUCH_NONE;
    vTaskDelay(pdMS_TO_TICKS(20));
    unsigned x, y;
    if (!read_touch(&x, &y)) {
        return CYD_TOUCH_NONE;
    }
    touch_down = true;
    if (!settings_open) {
        if (y >= 190 && x >= 95 && x < 225) {
            settings_open = true;
            return CYD_TOUCH_OPEN_MENU;
        }
        if (x < DISPLAY_WIDTH / 2) return CYD_TOUCH_TUNE_DOWN;
        return CYD_TOUCH_TUNE_UP;
    }
    if (y < 82) return x < DISPLAY_WIDTH / 2 ? CYD_TOUCH_STEP_DOWN : CYD_TOUCH_STEP_UP;
    if (y < 130) return CYD_TOUCH_TOGGLE_AGC;
    if (y < 188 && x < DISPLAY_WIDTH / 2) return CYD_TOUCH_GAIN_DOWN;
    if (y < 188) return CYD_TOUCH_GAIN_UP;
    settings_open = false;
    return CYD_TOUCH_CLOSE_MENU;
}

void cyd_display_init(void) {
    const int display_pins[] = {
        CONFIG_ESP_SDR_CYD_TFT_MOSI_PIN,
        CONFIG_ESP_SDR_CYD_TFT_SCLK_PIN,
        CONFIG_ESP_SDR_CYD_TFT_CS_PIN,
        CONFIG_ESP_SDR_CYD_TFT_DC_PIN,
        CONFIG_ESP_SDR_CYD_TFT_BACKLIGHT_PIN,
        CONFIG_ESP_SDR_CYD_TFT_RESET_PIN,
        TOUCH_CLK_PIN,
        TOUCH_MOSI_PIN,
        TOUCH_MISO_PIN,
        TOUCH_CS_PIN,
        TOUCH_IRQ_PIN,
    };
    for (unsigned j = 0; j < sizeof(display_pins) / sizeof(display_pins[0]); j++) {
        if (display_pins[j] < 0) continue;
        for (unsigned k = 0; k < j; k++)
            if (display_pins[k] == display_pins[j]) ESP_ERROR_CHECK(ESP_ERR_INVALID_ARG);
    }
    uint64_t pins = (1ULL << CONFIG_ESP_SDR_CYD_TFT_DC_PIN) |
                    (1ULL << CONFIG_ESP_SDR_CYD_TFT_CS_PIN) |
                    (1ULL << CONFIG_ESP_SDR_CYD_TFT_BACKLIGHT_PIN) |
                    gpio_mask(TOUCH_CLK_PIN) | gpio_mask(TOUCH_MOSI_PIN) | gpio_mask(TOUCH_CS_PIN);
    if (CONFIG_ESP_SDR_CYD_TFT_RESET_PIN >= 0)
        pins |= gpio_mask(CONFIG_ESP_SDR_CYD_TFT_RESET_PIN);
    gpio_config_t outputs = {
        .pin_bit_mask = pins,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    ESP_ERROR_CHECK(gpio_set_level(TOUCH_CS_PIN, 1));
    ESP_ERROR_CHECK(gpio_set_level(TOUCH_CLK_PIN, 0));
    gpio_config_t touch_miso = {
        .pin_bit_mask = gpio_mask(TOUCH_MISO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&touch_miso));
    gpio_config_t touch_irq = {
        .pin_bit_mask = gpio_mask(TOUCH_IRQ_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&touch_irq));
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_CS_PIN, 1));
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_DC_PIN, 0));
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_BACKLIGHT_PIN, 1));
    if (CONFIG_ESP_SDR_CYD_TFT_RESET_PIN >= 0) {
        ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_RESET_PIN, 1));
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_RESET_PIN, 0));
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_RESET_PIN, 1));
    }

    spi_bus_config_t bus = {
        .mosi_io_num = CONFIG_ESP_SDR_CYD_TFT_MOSI_PIN,
        .miso_io_num = -1,
        .sclk_io_num = CONFIG_ESP_SDR_CYD_TFT_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(plot_transfer),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t device_config = {
        .clock_speed_hz = 20 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device_config, &display));

    write_command(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));
    write_command(0x28);
    const uint8_t power_on_sequence[] = {0x64, 0x03, 0x12, 0x81};
    const uint8_t power_b[] = {0x00, 0xc1, 0x30};
    const uint8_t driver_timing_a[] = {0x85, 0x00, 0x78};
    const uint8_t driver_timing_b[] = {0x00, 0x00};
    const uint8_t display_timing[] = {0x39, 0x2c, 0x00, 0x34, 0x02};
    const uint8_t pump_ratio[] = {0x20};
    const uint8_t power_control_1[] = {0x23};
    const uint8_t power_control_2[] = {0x10};
    const uint8_t vcom_1[] = {0x3e, 0x28};
    const uint8_t vcom_2[] = {0x86};
    const uint8_t orientation[] = {0x28};
    const uint8_t pixel_format[] = {0x55};
    const uint8_t frame_rate[] = {0x00, 0x18};
    const uint8_t display_function[] = {0x08, 0x82, 0x27};
    const uint8_t gamma_disable[] = {0x00};
    const uint8_t gamma_select[] = {0x01};
    const uint8_t gamma_positive[] = {0x0f, 0x31, 0x2b, 0x0c, 0x0e, 0x08, 0x4e, 0xf1,
                                      0x37, 0x07, 0x10, 0x03, 0x0e, 0x09, 0x00};
    const uint8_t gamma_negative[] = {0x00, 0x0e, 0x14, 0x03, 0x11, 0x07, 0x31, 0xc1,
                                      0x48, 0x08, 0x0f, 0x0c, 0x31, 0x36, 0x0f};
    write_register(0xcf, power_b, sizeof(power_b));
    write_register(0xed, power_on_sequence, sizeof(power_on_sequence));
    write_register(0xe8, driver_timing_a, sizeof(driver_timing_a));
    write_register(0xcb, display_timing, sizeof(display_timing));
    write_register(0xf7, pump_ratio, sizeof(pump_ratio));
    write_register(0xea, driver_timing_b, sizeof(driver_timing_b));
    write_register(0xc0, power_control_1, sizeof(power_control_1));
    write_register(0xc1, power_control_2, sizeof(power_control_2));
    write_register(0xc5, vcom_1, sizeof(vcom_1));
    write_register(0xc7, vcom_2, sizeof(vcom_2));
    write_register(0x36, orientation, sizeof(orientation));
    write_register(0x3a, pixel_format, sizeof(pixel_format));
    write_register(0xb1, frame_rate, sizeof(frame_rate));
    write_register(0xb6, display_function, sizeof(display_function));
    write_register(0xf2, gamma_disable, sizeof(gamma_disable));
    write_register(0x26, gamma_select, sizeof(gamma_select));
    write_register(0xe0, gamma_positive, sizeof(gamma_positive));
    write_register(0xe1, gamma_negative, sizeof(gamma_negative));
    write_command(0x11);
    vTaskDelay(pdMS_TO_TICKS(120));
    write_command(0x29);
    fill_rect(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, COLOR_BLACK);
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_ESP_SDR_CYD_TFT_BACKLIGHT_PIN, 1));
}

void cyd_display_home(unsigned frequency_mhz, unsigned step_mhz, bool hardware_agc, unsigned gain_code) {
    settings_open = false;
    capture_error_shown = false;
    draw_home(frequency_mhz, step_mhz, hardware_agc, gain_code);
}

void cyd_display_settings(unsigned step_mhz, bool hardware_agc, unsigned gain_code, unsigned gain_max) {
    settings_open = true;
    capture_error_shown = false;
    draw_settings(step_mhz, hardware_agc, gain_code, gain_max);
}

void cyd_display_draw_spectrum(const uint8_t *bins, unsigned n) {
    if (!bins || !n || settings_open) return;
    if (capture_error_shown) {
        draw_text(12, 82, "CAPTURE ERROR", COLOR_BLACK);
        capture_error_shown = false;
    }
    unsigned peak = 0;
    for (unsigned j = 1; j < n; j++)
        if (bins[j] > bins[peak]) peak = j;
    unsigned floor = bins[peak] > 48 ? bins[peak] - 48 : 0;
    uint8_t trace[PLOT_WIDTH];
    for (unsigned x = 0; x < PLOT_WIDTH; x++) {
        unsigned index = ((uint64_t)x * n / PLOT_WIDTH + n / 2) % n;
        unsigned level = bins[index] > floor ? bins[index] - floor : 0;
        trace[x] = PLOT_HEIGHT - 1 - (uint64_t)level * (PLOT_HEIGHT - 1) / 48;
    }
    set_window(PLOT_X, PLOT_Y, PLOT_X + PLOT_WIDTH - 1, PLOT_Y + PLOT_HEIGHT - 1);
    for (unsigned base_y = 0; base_y < PLOT_HEIGHT; base_y += PLOT_ROWS) {
        unsigned rows = PLOT_HEIGHT - base_y;
        if (rows > PLOT_ROWS) rows = PLOT_ROWS;
        for (unsigned dy = 0; dy < rows; dy++) {
            unsigned y = base_y + dy;
            for (unsigned x = 0; x < PLOT_WIDTH; x++) {
                uint16_t pixel = y >= trace[x] ? COLOR_GREEN : COLOR_BLACK;
                if (y % 29 == 0 || x % (PLOT_WIDTH / 4) == 0) pixel = COLOR_GRID;
                unsigned at = (dy * PLOT_WIDTH + x) * 2;
                plot_transfer[at] = pixel >> 8;
                plot_transfer[at + 1] = pixel;
            }
        }
        data(plot_transfer, rows * PLOT_WIDTH * 2);
    }
    deselect_display();
}

void cyd_display_capture_error(void) {
    if (!settings_open && !capture_error_shown) {
        draw_text(12, 82, "CAPTURE ERROR", COLOR_CYAN);
        capture_error_shown = true;
    }
}
