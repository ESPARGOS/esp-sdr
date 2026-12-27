/* ESP32-H2 burst SDR over native USB Serial/JTAG and UART0. */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_phy_init.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/soc.h"

#include "burst_phase.h"
#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#include "spectrum.h"
#include "rx_recalibration.h"
#include "rx_tuning.h"

/* H2 librftest bt_adctrig uses SRAM bank 2 and Bluetooth debug lanes 14–17. */
SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40830000, h2_rf_dump);
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x40820000)
#define SRAM_OWNER_REG 0x60095004u
extern void rftest_open_clk(void);
extern void bt_rx_force(unsigned);
extern void stop_tx_tone(unsigned);
extern void pbus_workmode(void);
extern void pbus_xpd_rx_on(unsigned);
extern void pbus_xpd_tx_off(void);
extern void set_rxclk_en(unsigned);
extern void set_chanfreq(unsigned, unsigned);
extern void phy_set_freq(unsigned, int);
static unsigned frequency_mhz = 2412;
static bool rx_ready;
#define H2_FREQ_MIN RX_FREQ_MIN
#define H2_FREQ_MAX RX_FREQ_MAX
static bool frequency_valid(unsigned mhz) {
    return mhz >= H2_FREQ_MIN && mhz <= H2_FREQ_MAX;
}
static void tune_rx(unsigned mhz) {
    static unsigned calibrated_mhz;
    if (calibrated_mhz != mhz || rx_recalibration_stale()) {
        rx_recalibrate(mhz);
        calibrated_mhz = mhz;
    }
    bool channel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
    /* Calibrate using a real Wi-Fi channel, then program exact PLL MHz.
     * The channel API otherwise rounds off-grid frequencies. This is an
     * attempt range; PLL lock and reception are not guaranteed throughout. */
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) phy_set_freq(mhz, 0);
}
#define send_bytes burst_serial_send
static void reply(const char *s) {
    (void)send_bytes(s, strlen(s));
}
#include "burst_gain.h"
#include "burst_limits.h"

static void prepare_rx(void) {
    if (rx_ready && !rx_recalibration_stale()) return;
    tune_rx(frequency_mhz);
    stop_tx_tone(1);
    pbus_workmode();
    pbus_xpd_tx_off();
    pbus_xpd_rx_on(1);
    set_rxclk_en(1);
    gain_apply();
    rx_ready = true;
}

/* H2 rc_cal/i2c_bbtop_init use seven-bit RC codes. Only BBTOP 0
 * changed the capture-path bandwidth in per-register hardware sweeps.
 * Apply per snapshot and restore before returning, including timeouts. */
extern unsigned chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
static int rx_filter = -1;
static unsigned rx_filter_saved;
static void rx_filter_apply(void) {
    rx_filter_saved = chip_i2c_readReg(0x67, 1, 0);
    if (rx_filter >= 0) chip_i2c_writeReg(0x67, 1, 0, (rx_filter_saved & ~127u) | (unsigned)rx_filter);
}
static void rx_filter_restore(void) {
    if (rx_filter >= 0) chip_i2c_writeReg(0x67, 1, 0, rx_filter_saved);
}

#include "burst_capture.h"
static portMUX_TYPE capture_mux = portMUX_INITIALIZER_UNLOCKED;
/* Run one snapshot into IQ_BUFFER. Returns NULL on success, else the error reply. */
/* The CAPPHASE wait and the trigger run from IRAM: after a retune or other
 * commands this code is not in the flash cache, and loading it would delay
 * the trigger by several microseconds. */
static bool IRAM_ATTR __attribute__((noinline)) dump_trigger(uint32_t owner, uint32_t ctrl, int64_t *start) {
    if (!burst_phase_try_begin()) return false;
    *start = esp_timer_get_time();
    REG_WRITE(0x600a4c04, 0);
    REG_WRITE(0x600a4c14, 14u | (15u << 6) | (16u << 12) | (17u << 18));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~(31u << 10)) | (1u << 12));
    __asm__ volatile("fence rw,rw" ::: "memory");
    REG_WRITE(0x600a4c04, ctrl);
    REG_WRITE(0x600a4c04, ctrl | (1u << 19));
    burst_phase_end();
    REG_WRITE(0x600a4c04, ctrl);
    return true;
}

static const char *dump_iq(unsigned n, unsigned divider, unsigned *capture_us) {
    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    rx_filter_apply();
    /* Prevent task/interrupt interleaving during the bank handoff and
     * bounded snapshot (a few hundred microseconds at the maximum sample count). */
retry:
    if (!burst_phase_prepare()) {
        rx_filter_restore();
        return "ERR capture_timeout\n";
    }
    taskENTER_CRITICAL(&capture_mux);
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    uint32_t trigger = REG_READ(0x600a20b4);
    uint32_t dump_mode = REG_READ(0x600a4c08);
    uint32_t lanes = REG_READ(0x600a4c14);
    REG_WRITE(0x600a20b4, trigger & ~1u);
    REG_WRITE(0x600a4c08, dump_mode | (15u << 15));
    /* H2 dump-clock selectors 0/1/2/3 sample every 1/2/3/5 ADC clocks. */
    unsigned clock = divider == 7 ? 0u : divider == 6 ? 1u : divider == 8 ? 2u : 3u;
    uint32_t ctrl = 0x80000000u | (clock << 15) | n;
    int64_t start;
    if (!dump_trigger(owner, ctrl, &start)) {
        REG_WRITE(0x600a4c08, dump_mode);
        REG_WRITE(0x600a20b4, trigger);
        taskEXIT_CRITICAL(&capture_mux);
        goto retry;
    }
    while (!(REG_READ(0x600a4c04) & (1u << 18)) && esp_timer_get_time() - start < 20000) {}
    bool done = (REG_READ(0x600a4c04) & (1u << 18)) != 0;
    uint32_t elapsed = esp_timer_get_time() - start;
    REG_WRITE(0x600a4c04, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    REG_WRITE(0x600a4c14, lanes);
    REG_WRITE(0x600a4c08, dump_mode);
    REG_WRITE(0x600a20b4, trigger);
    __asm__ volatile("fence rw,rw" ::: "memory");
    taskEXIT_CRITICAL(&capture_mux);
    rx_filter_restore();
    if (!done) return "ERR capture_timeout\n";
    for (unsigned j = 0; j < n; j++)
        if (IQ_BUFFER[j] == 0xa5a0055au) return "ERR capture_incomplete\n";
    *capture_us = elapsed;
    return NULL;
}

/* The H2's Bluetooth AGC only tracks the signal while the link layer receives
 * packets. During a capture it parks in a fixed state with a large DC offset,
 * and an external test tone does not show up at all. So "hardware" gain mode
 * runs a small AGC here instead: probe captures adjust the forced gain until
 * the peak sample sits well inside the ADC range. On the tested board, indices
 * 2..56 are monotonic at roughly 1 dB per step; outside that range the table
 * saturates or collapses. */
#define AGC_MIN    2
#define AGC_MAX    56 /* same limit as gain_max() */
#define AGC_PROBE  512
#define AGC_TARGET 256 /* of 511 */
static unsigned agc_index = 30;
static unsigned probe_peak(void) {
    unsigned peak = 0;
    for (unsigned j = 0; j < AGC_PROBE; j++) {
        int i = IQ_BUFFER[j] & 1023, q = (IQ_BUFFER[j] >> 10) & 1023;
        i = i >= 512 ? 1024 - i : i;
        q = q >= 512 ? 1024 - q : q;
        if ((unsigned)i > peak) peak = i;
        if ((unsigned)q > peak) peak = q;
    }
    return peak;
}
static void software_agc(unsigned divider) {
    for (int round = 0; round < 6; round++) {
        force_rx_gain(1, agc_index);
        bt_rx_force(1);
        unsigned elapsed;
        if (dump_iq(AGC_PROBE, divider, &elapsed)) return;
        unsigned peak = probe_peak();
        int step;
        if (peak >= 448)
            step = -10; /* clipping: the true level is unknown */
        else if (peak < AGC_TARGET / 2)
            step = peak ? (int)lroundf(20.0f * log10f((float)AGC_TARGET / (float)peak)) : 20;
        else
            return;
        if (step > 20) step = 20;
        int next = (int)agc_index + step;
        next = next < AGC_MIN ? AGC_MIN : next > AGC_MAX ? AGC_MAX : next;
        if ((unsigned)next == agc_index) return;
        agc_index = next;
    }
}

static bool acquire_iq(unsigned n, unsigned divider, unsigned *capture_us) {
    if (divider < 6 || divider > 9) {
        reply("ERR rate\n");
        return false;
    }
    prepare_rx();
    if (gain_mode == GAIN_HARDWARE) {
        /* Only the requested capture should consume the phase and its retries. */
        bool armed = burst_phase.armed;
        burst_phase_disarm();
        software_agc(divider);
        if (armed) burst_phase_arm();
    }
    const char *error = dump_iq(n, divider, capture_us);
    if (error) reply(error);
    return !error;
}

static bool spectrum_acquire(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed) {
    bool ok = acquire_iq(n, rate, elapsed);
    *data = IQ_BUFFER;
    return ok;
}

static bool capture(unsigned n, unsigned divider, unsigned format) {
    unsigned elapsed;
    if (!acquire_iq(n, divider, &elapsed)) return false;
    return burst_send_capture(n, format, elapsed);
}

#define BURST_ID       "H2SDR"
#define BURST_MAX_RATE 9
#include "burst_commands.h"

static void handle_command(char *line) {
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
    if (spectrum_command(line, frequency_mhz, spectrum_acquire)) return;
    if (limits_command(line)) return;
    if (gain_command(line)) return;
    if (burst_common_command(line)) return;
    unsigned n;
    char extra;
    if (!strcmp(line, "CAPS")) {
        reply("CAPS VERSION GPIO SPEC SPECN SPECCAPS SPECSTAT DCT UARTBAUD RXLIMITS SERIALLEASE "
#if CONFIG_ESP_SDR_UART_ENABLED
              "DUALSERIAL "
#endif
              "TUNEEXT LPFANA GAIN HWAGC IQ8 CAPPHASE\n");
    } else if (sscanf(line, "BANDWIDTH %u %c", &n, &extra) == 1 &&
               (!n || (n >= RX_BANDWIDTH_MIN && n <= RX_BANDWIDTH_MAX))) {
        rx_filter = rx_bandwidth_dcap(n);
        reply("OK\n");
    } else if (!strcmp(line, "LPF AUTO")) {
        rx_filter = -1;
        reply("OK\n");
    } else if (sscanf(line, "LPF %u %c", &n, &extra) == 1 && n <= 127) {
        rx_filter = n;
        reply("OK\n");
    } else if (!strcmp(line, "LPF?")) {
        char answer[64];
        snprintf(answer, sizeof(answer), "LPF %d %u\n", rx_filter, chip_i2c_readReg(0x67, 1, 0) & 127u);
        reply(answer);
    } else
        reply("ERR command\n");
}

void app_main(void) {
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 8192, .rx_buffer_size = 8192};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    esp_phy_enable(PHY_MODEM_BT);
    rftest_open_clk();
    rx_h2_calibrate_iq_at_boot();
    prepare_rx();
    esp_log_level_set("*", ESP_LOG_NONE);
    (void)usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
    burst_serial_init();
    burst_serial_serve(handle_command);
}
