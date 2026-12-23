/* Original ESP32 RX-only backend for the ESP-SDR burst protocol.
 * Register sequence derived from ESP-IDF's ESP32 librftest.a: adctrig/mac_init.
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if !defined(CONFIG_ESP_SDR_CYD_DISPLAY) || !CONFIG_ESP_SDR_CYD_DISPLAY
#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#endif
#include "spectrum.h"
#include "rx_recalibration.h"
#include "rx_tuning.h"
#include "rx_lo.h"
#include "rx_bandwidth.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_rom_crc.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#if defined(CONFIG_ESP_SDR_CYD_DISPLAY) && CONFIG_ESP_SDR_CYD_DISPLAY
#include "nvs.h"
#endif
#include "soc/soc.h"
#include "soc/rtc.h"
#include "soc/dport_reg.h"
#include "soc/dport_access.h"
#include "heap_memory_layout.h"
#if defined(CONFIG_ESP_SDR_CYD_DISPLAY) && CONFIG_ESP_SDR_CYD_DISPLAY
#include "cyd_display.h"
#endif

/* Reserve both SRAM banks, including their instruction aliases. Mode 2 only
 * exposes 32 KiB to MAC; mode 3 exposes the entire 64 KiB capture aperture. */
SOC_RESERVE_MEMORY_REGION(0x3ffe8000, 0x3fff8000, esp32_rf_dump);
#define DUMP_CTRL   0x60033d90u
#define DUMP_STATUS 0x60033d94u
#define DUMP_BYTES  0x60033dc4u
#define RX_GAIN     0x3ff5c02cu
#define ADC_CTRL    0x3ff460a0u
#define ADC_ON_FORCE (BIT(9) | BIT(8)) /* Force-enable and ADC-on value. */
#define CAPACITY    16384u
#define MAX_SAMPLES (CAPACITY - 4)
#define SENTINEL    0xa55aa55au
static uint32_t *const samples = (void *)0x3ffe8000;
static unsigned gain_max, gain_code = 40;
static bool hardware_agc = true;
static unsigned frequency_mhz = 2412;
/* Original ESP32 BBTOP RX filter: registers 1/2, seven-bit capacitor DAC.
 * Preserve bit 7 and restore PHY calibration before any retune or transfer. */
static int rx_filter = -1;
extern unsigned rom_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
static unsigned filter_saved[2];
static void filter_apply(void) {
    for (unsigned j = 0; j < 2; j++) {
        filter_saved[j] = rom_chip_i2c_readReg(0x67, 1, 1 + j);
        if (rx_filter >= 0)
            rom_chip_i2c_writeReg(0x67, 1, 1 + j, (filter_saved[j] & ~127u) | (unsigned)rx_filter);
    }
    esp_rom_delay_us(10);
}
static void filter_restore(void) {
    if (rx_filter >= 0)
        for (unsigned j = 0; j < 2; j++) rom_chip_i2c_writeReg(0x67, 1, 1 + j, filter_saved[j]);
}
extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_rx_on(int);
extern void rom_pbus_xpd_tx_off(void);
extern void rom_set_rxclk_en(int);

static void reply(const char *fmt, ...) {
#if !defined(CONFIG_ESP_SDR_CYD_DISPLAY) || !CONFIG_ESP_SDR_CYD_DISPLAY
    char text[256];
    va_list ap;
    va_start(ap, fmt);
    int length = vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    if (length > 0) burst_serial_send(text, length < sizeof(text) ? length : sizeof(text) - 1);
#else
    (void)fmt;
#endif
}

static void tune_rx(unsigned mhz);
static void apply_gain(void);
static bool rx_ready;
static void prepare_rx(void) {
    if (!rx_ready || rx_recalibration_stale()) {
        tune_rx(frequency_mhz);
        rx_ready = true;
    }
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    /* PBUS work-mode setup releases a forced RX gain; apply it afterwards. */
    apply_gain();
    if (rx_lo_select(rx_lo_plan(frequency_mhz).alternate)) esp_rom_delay_us(3000);
}

/* Clock selectors: 0=16 MS/s, 1=80 MS/s, 2=40 MS/s. Hardware sampling,
 * not software decimation. Rates inferred from capture-duration slopes. */
static bool acquire_iq(unsigned n, unsigned source, unsigned clock, unsigned *capture_us) {
    if (n < 256 || n > MAX_SAMPLES || source > 3 || clock > 2) {
        reply("ERR args\n");
        return false;
    }
    if (rx_recalibration_stale()) prepare_rx();
    REG_WRITE(DUMP_CTRL, 0);
    for (unsigned j = 0; j < CAPACITY; j++) samples[j] = SENTINEL;
    filter_apply();
    /* RX clock forcing alone does not keep the ADC on. PHY gating otherwise
     * inserts short runs of the inactive converter's fixed I/Q value. */
    uint32_t adc_on = DPORT_REG_READ(ADC_CTRL) & ADC_ON_FORCE;
    DPORT_REG_WRITE(ADC_CTRL, DPORT_REG_READ(ADC_CTRL) | ADC_ON_FORCE);
    esp_rom_delay_us(2);
    uint32_t owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
    uint32_t byte_select = REG_READ(DUMP_BYTES);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG,
                    (owner & ~DPORT_MAC_DUMP_MODE_M) | (3 << DPORT_MAC_DUMP_MODE_S));
    REG_WRITE(DUMP_BYTES, 0x03020100); /* Four distinct bytes, as in mac_init. */
    uint32_t ctrl = n | (source << 20) | ((clock == 0) << 16) | ((clock == 2) << 15);
    REG_WRITE(DUMP_CTRL, ctrl | BIT(31));
    int64_t start = esp_timer_get_time();
    REG_SET_BIT(DUMP_CTRL, BIT(19));
    REG_CLR_BIT(DUMP_CTRL, BIT(19));
    while (!(REG_READ(DUMP_CTRL) & BIT(18)) && esp_timer_get_time() - start < 20000) {}
    uint32_t result = REG_READ(DUMP_CTRL), status = REG_READ(DUMP_STATUS);
    unsigned elapsed = esp_timer_get_time() - start;
    REG_WRITE(DUMP_CTRL, 0);
    esp_rom_delay_us(10);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
    REG_WRITE(DUMP_BYTES, byte_select);
    DPORT_REG_WRITE(ADC_CTRL, (DPORT_REG_READ(ADC_CTRL) & ~ADC_ON_FORCE) | adc_on);
    filter_restore();
    if (!(result & BIT(18)) || (status & 0x7fff) != n) {
        reply("ERR capture_timeout\n");
        return false;
    }
    for (unsigned j = 0; j < CAPACITY; j++) {
        if ((j < n && samples[j] == SENTINEL) || (j >= n && samples[j] != SENTINEL)) {
            reply("ERR capture_memory %u\n", j);
            return false;
        }
    }
    *capture_us = elapsed;
    return true;
}

static bool spectrum_acquire(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed) {
    unsigned clock = rate == 6 ? 0 : rate == 1 ? 2 : 1;
    bool ok = acquire_iq(n, 0, clock, elapsed);
    *data = samples;
    return ok;
}

#include "ring_probe.h"

static void apply_gain(void) {
    uint32_t gain = REG_READ(RX_GAIN);
    if (hardware_agc)
        REG_CLR_BIT(RX_GAIN, BIT(23));
    else
        REG_WRITE(RX_GAIN, (gain & 0x7fffff) | (gain_code << 24) | BIT(23));
}

extern void set_chanfreq(unsigned mhz, unsigned mode);
extern void rom_set_rf_freq_offset(unsigned crystal, unsigned mhz, int offset);

static void tune_rx(unsigned mhz) {
    static unsigned calibrated_mhz;
    if (calibrated_mhz != mhz || rx_recalibration_stale()) {
        rx_recalibrate(mhz);
        calibrated_mhz = mhz;
    }
    rx_lo_plan_t plan = rx_lo_plan(mhz);
    rx_lo_select(false);
    bool channel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
    /* Calibrate on a real channel before bypassing the channel-number mapping.
     * Use the PHY entry point even for repeated requests: the Wi-Fi API can
     * skip a channel it thinks is already selected after a direct PLL retune. */
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) {
        unsigned xtal = rtc_clk_xtal_freq_get();
        /* Channel setup pins its capacitor code. Release it before the ROM
         * retune, otherwise the SDM changes but the PLL can remain unlocked. */
        unsigned cap = ram_chip_i2c_readReg(0x62, 1, 0);
        ram_chip_i2c_writeReg(0x62, 1, 0, cap & ~0x80u);
        /* This ROM uses 1/1024 MHz offsets, unlike the newer kHz API. */
        int offset = (plan.offset_khz * 1024 + 500) / 1000;
        rom_set_rf_freq_offset(xtal == 26 ? 1 : xtal == 24 ? 2 : 0, plan.mhz, offset);
    }
}

#if !defined(CONFIG_ESP_SDR_CYD_DISPLAY) || !CONFIG_ESP_SDR_CYD_DISPLAY
#define IQ_BUFFER  samples
#define IQ_WORDS   MAX_SAMPLES
#define send_bytes burst_serial_send
#include "burst_capture.h"
#endif

/* Rate codes 0, 1 and 6 (80, 40 and 16 MS/s) are dump clocks 1, 2 and 0. */
#if !defined(CONFIG_ESP_SDR_CYD_DISPLAY) || !CONFIG_ESP_SDR_CYD_DISPLAY
static bool capture(unsigned n, unsigned rate, unsigned format) {
    unsigned elapsed;
    if (rate != 0 && rate != 1 && rate != 6) {
        reply("ERR rate\n");
        return false;
    }
    if (!acquire_iq(n, 0, rate == 0 ? 1 : rate == 1 ? 2 : 0, &elapsed)) return false;
    return burst_send_capture(n, format, elapsed);
}

#define frequency_valid rx_frequency_valid
#define BURST_ID        "ESP32SDR"
#define BURST_MAX_RATE  6
#include "burst_commands.h"

static void command(char *line) {
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
#ifdef RING_PROBE
    if (ring_probe_command(line)) return;
#endif
    if (spectrum_command(line, frequency_mhz, spectrum_acquire)) return;
    if (burst_common_command(line)) return;
    unsigned n;
    char extra;
    if (!strcmp(line, "CAPS"))
        reply(
            "CAPS VERSION GPIO SPEC SPECN SPECCAPS SPECSTAT DCT UARTBAUD RXLIMITS SERIALLEASE TUNEEXT RX40 RX16 LPFANA GAIN HWAGC IQ8\n");
    else if (sscanf(line, "BANDWIDTH %u %c", &n, &extra) == 1 &&
             (!n || (n >= RX_BANDWIDTH_MIN && n <= RX_BANDWIDTH_MAX))) {
        rx_filter = rx_bandwidth_dcap(n);
        reply("OK\n");
    } else if (!strcmp(line, "LPF AUTO")) {
        rx_filter = -1;
        reply("OK\n");
    } else if (sscanf(line, "LPF %u %c", &n, &extra) == 1 && n <= 127) {
        rx_filter = n;
        reply("OK\n");
    } else if (!strcmp(line, "LPF?"))
        reply("LPF %d %u %u\n", rx_filter, rom_chip_i2c_readReg(0x67, 1, 1),
              rom_chip_i2c_readReg(0x67, 1, 2));
    else if (!strcmp(line, "LIMITS?")) {
        reply(
            "LIMITS {\"gain\":[0,%u,1],\"bandwidth\":[%u,%u,1,0],\"rates\":[80000000,40000000,16000000],\"bits\":[8,10]}\n",
            gain_max, RX_BANDWIDTH_MIN, RX_BANDWIDTH_MAX);
    } else if (!strcmp(line, "GAIN?"))
        reply("GAIN %s %d 0 %u %u\n", hardware_agc ? "HARDWARE" : "MANUAL",
              hardware_agc ? -1 : (int)gain_code, gain_max, (unsigned)((REG_READ(RX_GAIN) >> 23) & 1));
    else if (!strcmp(line, "GAIN HARDWARE")) {
        hardware_agc = true;
        apply_gain();
        reply("OK\n");
    } else if (sscanf(line, "GAIN MANUAL %u %c", &n, &extra) == 1 && n <= gain_max) {
        hardware_agc = false;
        gain_code = n;
        apply_gain();
        reply("OK\n");
    } else
        reply("ERR command\n");
}
#endif

#if defined(CONFIG_ESP_SDR_CYD_DISPLAY) && CONFIG_ESP_SDR_CYD_DISPLAY
#define CYD_DEFAULT_FREQUENCY_MHZ 2412
#define CYD_DEFAULT_TUNING_STEP_MHZ 1
#define CYD_DEFAULT_FFT_SIZE 512
#define CYD_DEFAULT_RATE_CODE 1
#define CYD_DEFAULT_DYNAMIC_RANGE_DB 30
#define CYD_DEFAULT_WATERFALL true
#define CYD_DEFAULT_HARDWARE_AGC true
#define CYD_DEFAULT_GAIN_CODE 40

static unsigned tuning_step_mhz = CYD_DEFAULT_TUNING_STEP_MHZ;
static unsigned display_fft_size = CYD_DEFAULT_FFT_SIZE;
static unsigned display_rate_code = CYD_DEFAULT_RATE_CODE;
static unsigned display_dynamic_range_db = CYD_DEFAULT_DYNAMIC_RANGE_DB;
static bool display_waterfall = CYD_DEFAULT_WATERFALL;
static uint8_t display_bins[2048];
#define CYD_SPECTRUM_INTERVAL_US 100000

typedef struct {
    uint32_t magic;
    uint32_t step_mhz;
    uint32_t fft_size;
    uint32_t rate_code;
    uint32_t dynamic_range_db;
    uint8_t waterfall;
    uint8_t hardware_agc;
    uint8_t gain_code;
} cyd_settings_t;

static const unsigned tuning_steps[] = {1, 5, 10, 25, 50};
static const unsigned fft_sizes[] = {256, 512, 1024, 2048};
static const unsigned sample_rates[] = {6, 1, 0};
static const unsigned dynamic_ranges[] = {20, 30, 40, 50};

static bool contains(const unsigned *values, unsigned count, unsigned value) {
    for (unsigned j = 0; j < count; j++)
        if (values[j] == value) return true;
    return false;
}

static void load_cyd_settings(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open("cyd", NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err != ESP_OK) ESP_ERROR_CHECK(err);
    cyd_settings_t settings;
    size_t size = sizeof(settings);
    err = nvs_get_blob(handle, "analyzer", &settings, &size);
    nvs_close(handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err == ESP_ERR_NVS_INVALID_LENGTH) return;
    if (err != ESP_OK) ESP_ERROR_CHECK(err);
    if (size != sizeof(settings) || settings.magic != 0x43594431 ||
        !contains(tuning_steps, sizeof(tuning_steps) / sizeof(tuning_steps[0]), settings.step_mhz) ||
        !contains(fft_sizes, sizeof(fft_sizes) / sizeof(fft_sizes[0]), settings.fft_size) ||
        !contains(sample_rates, sizeof(sample_rates) / sizeof(sample_rates[0]), settings.rate_code) ||
        !contains(dynamic_ranges, sizeof(dynamic_ranges) / sizeof(dynamic_ranges[0]), settings.dynamic_range_db) ||
        settings.waterfall > 1 || settings.hardware_agc > 1 || settings.gain_code > gain_max)
        return;
    tuning_step_mhz = settings.step_mhz;
    display_fft_size = settings.fft_size;
    display_rate_code = settings.rate_code;
    display_dynamic_range_db = settings.dynamic_range_db;
    display_waterfall = settings.waterfall;
    hardware_agc = settings.hardware_agc;
    gain_code = settings.gain_code;
    apply_gain();
}

static void save_cyd_settings(void) {
    const cyd_settings_t settings = {
        .magic = 0x43594431,
        .step_mhz = tuning_step_mhz,
        .fft_size = display_fft_size,
        .rate_code = display_rate_code,
        .dynamic_range_db = display_dynamic_range_db,
        .waterfall = display_waterfall,
        .hardware_agc = hardware_agc,
        .gain_code = gain_code,
    };
    nvs_handle_t handle;
    ESP_ERROR_CHECK(nvs_open("cyd", NVS_READWRITE, &handle));
    esp_err_t err = nvs_set_blob(handle, "analyzer", &settings, sizeof(settings));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    ESP_ERROR_CHECK(err);
}

static void reset_cyd_settings(void) {
    frequency_mhz = CYD_DEFAULT_FREQUENCY_MHZ;
    tuning_step_mhz = CYD_DEFAULT_TUNING_STEP_MHZ;
    display_fft_size = CYD_DEFAULT_FFT_SIZE;
    display_rate_code = CYD_DEFAULT_RATE_CODE;
    display_dynamic_range_db = CYD_DEFAULT_DYNAMIC_RANGE_DB;
    display_waterfall = CYD_DEFAULT_WATERFALL;
    hardware_agc = CYD_DEFAULT_HARDWARE_AGC;
    gain_code = CYD_DEFAULT_GAIN_CODE;
    apply_gain();
    rx_ready = false;
    prepare_rx();
    save_cyd_settings();
}

static unsigned display_rate_mhz(void) {
    return display_rate_code == 0 ? 80 : display_rate_code == 1 ? 40 : 16;
}

static void local_ui(void) {
    int64_t next_spectrum = 0;
    cyd_display_home(frequency_mhz, tuning_step_mhz, display_fft_size, display_rate_mhz(),
                     display_dynamic_range_db, hardware_agc, gain_code);
    while (true) {
        cyd_touch_action_t action = cyd_display_touch();
        bool redraw_home = false;
        bool redraw_settings = false;
        bool save_settings = false;
        switch (action) {
        case CYD_TOUCH_TUNE_DOWN:
        case CYD_TOUCH_TUNE_UP: {
            unsigned next = frequency_mhz;
            if (action == CYD_TOUCH_TUNE_DOWN && next > RX_FREQ_MIN + tuning_step_mhz)
                next -= tuning_step_mhz;
            else if (action == CYD_TOUCH_TUNE_UP && next < RX_FREQ_MAX - tuning_step_mhz)
                next += tuning_step_mhz;
            else if (action == CYD_TOUCH_TUNE_DOWN)
                next = RX_FREQ_MIN;
            else
                next = RX_FREQ_MAX;
            if (rx_frequency_valid(next) && next != frequency_mhz) {
                frequency_mhz = next;
                rx_ready = false;
                prepare_rx();
                next_spectrum = 0;
            }
            redraw_home = true;
            break;
        }
        case CYD_TOUCH_OPEN_MENU:
            redraw_settings = true;
            break;
        case CYD_TOUCH_CLOSE_MENU:
            redraw_home = true;
            break;
        case CYD_TOUCH_RESET_DEFAULTS:
            reset_cyd_settings();
            next_spectrum = 0;
            redraw_home = true;
            break;
        case CYD_TOUCH_RESET_CANCEL:
            redraw_settings = true;
            break;
        case CYD_TOUCH_STEP_DOWN:
        case CYD_TOUCH_STEP_UP: {
            unsigned index = 0;
            while (index < sizeof(tuning_steps) / sizeof(tuning_steps[0]) &&
                   tuning_steps[index] != tuning_step_mhz)
                index++;
            if (action == CYD_TOUCH_STEP_DOWN && index) index--;
            if (action == CYD_TOUCH_STEP_UP && index + 1 < sizeof(tuning_steps) / sizeof(tuning_steps[0])) index++;
            tuning_step_mhz = tuning_steps[index];
            redraw_settings = true;
            save_settings = true;
            break;
        }
        case CYD_TOUCH_FFT_DOWN:
        case CYD_TOUCH_FFT_UP: {
            unsigned index = 0;
            while (index < sizeof(fft_sizes) / sizeof(fft_sizes[0]) && fft_sizes[index] != display_fft_size)
                index++;
            if (action == CYD_TOUCH_FFT_DOWN && index) index--;
            if (action == CYD_TOUCH_FFT_UP && index + 1 < sizeof(fft_sizes) / sizeof(fft_sizes[0])) index++;
            display_fft_size = fft_sizes[index];
            next_spectrum = 0;
            redraw_settings = true;
            save_settings = true;
            break;
        }
        case CYD_TOUCH_RATE_DOWN:
        case CYD_TOUCH_RATE_UP: {
            unsigned index = 0;
            while (index < sizeof(sample_rates) / sizeof(sample_rates[0]) &&
                   sample_rates[index] != display_rate_code)
                index++;
            if (action == CYD_TOUCH_RATE_DOWN && index) index--;
            if (action == CYD_TOUCH_RATE_UP && index + 1 < sizeof(sample_rates) / sizeof(sample_rates[0])) index++;
            display_rate_code = sample_rates[index];
            next_spectrum = 0;
            redraw_settings = true;
            save_settings = true;
            break;
        }
        case CYD_TOUCH_WATERFALL_TOGGLE:
            display_waterfall = !display_waterfall;
            redraw_settings = true;
            save_settings = true;
            break;
        case CYD_TOUCH_RANGE_DOWN:
        case CYD_TOUCH_RANGE_UP: {
            unsigned index = 0;
            while (index < sizeof(dynamic_ranges) / sizeof(dynamic_ranges[0]) &&
                   dynamic_ranges[index] != display_dynamic_range_db)
                index++;
            if (action == CYD_TOUCH_RANGE_DOWN && index) index--;
            if (action == CYD_TOUCH_RANGE_UP && index + 1 < sizeof(dynamic_ranges) / sizeof(dynamic_ranges[0]))
                index++;
            display_dynamic_range_db = dynamic_ranges[index];
            redraw_settings = true;
            save_settings = true;
            break;
        }
        case CYD_TOUCH_TOGGLE_AGC:
            hardware_agc = !hardware_agc;
            apply_gain();
            redraw_settings = true;
            save_settings = true;
            break;
        case CYD_TOUCH_GAIN_DOWN:
            if (!hardware_agc && gain_code) gain_code--;
            apply_gain();
            redraw_settings = true;
            save_settings = true;
            break;
        case CYD_TOUCH_GAIN_UP:
            if (!hardware_agc && gain_code < gain_max) gain_code++;
            apply_gain();
            redraw_settings = true;
            save_settings = true;
            break;
        default:
            break;
        }
        if (redraw_settings)
            cyd_display_settings(tuning_step_mhz, display_fft_size, display_rate_mhz(), display_waterfall,
                                 display_dynamic_range_db, hardware_agc, gain_code, gain_max);
        else if (redraw_home)
            cyd_display_home(frequency_mhz, tuning_step_mhz, display_fft_size, display_rate_mhz(),
                             display_dynamic_range_db, hardware_agc, gain_code);
        if (save_settings) save_cyd_settings();

        int64_t now = esp_timer_get_time();
        if (now >= next_spectrum) {
            if (spectrum_snapshot(display_fft_size, display_rate_code, spectrum_acquire, display_bins))
                cyd_display_draw_spectrum(display_bins, display_fft_size, display_dynamic_range_db,
                                          display_waterfall);
            else
                cyd_display_capture_error();
            next_spectrum = now + CYD_SPECTRUM_INTERVAL_US;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
#endif

void app_main(void) {
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
    prepare_rx();
    gain_max = (REG_READ(RX_GAIN) >> 8) & 127;
    REG_CLR_BIT(RX_GAIN, BIT(23)); /* Hardware AGC is the default. */
    fflush(stdout);
#if defined(CONFIG_ESP_SDR_CYD_DISPLAY) && CONFIG_ESP_SDR_CYD_DISPLAY
    cyd_display_init();
    cyd_display_calibrate_if_needed();
    load_cyd_settings();
    local_ui();
#else
    burst_serial_init();
    burst_serial_serve(command);
#endif
}
