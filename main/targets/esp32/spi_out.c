/* Snapshots over SPI for the original ESP32, whose only other way out is a serial bridge. The host clocks one transaction of
 * SPI_OUT_BLOCK bytes: a 32-byte header and up to 32 KiB of samples, straight from the capture memory. The ready line changes
 * level for each block on offer. Commands and replies stay on UART0. The pins are taken by the first SPI command, not at boot,
 * so that a board without the wires keeps them. */
#include "spi_out.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "burst_serial.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"

/* SPI3's own pins: past the GPIO matrix, whose delay would cost speed. */
enum { PIN_CLOCK = 18, PIN_DATA = 19, PIN_SELECT = 5, PIN_READY = 4 };

typedef struct __attribute__((packed, aligned(4))) {
    char magic[4];  /* "SPB1" */
    uint32_t seq;   /* block number since the command, from 0; a repeated block keeps its number */
    uint32_t bytes; /* payload bytes that follow; the rest of the block is filler */
    uint32_t check; /* magic ^ seq ^ bytes ^ 0x5a5aa5a5 */
    uint32_t crc;   /* CRC-32 of the payload */
    uint32_t spare[3];
} header_t;
_Static_assert(sizeof(header_t) == SPI_OUT_HEADER, "SPI block header layout");

static bool open;
static volatile unsigned level;
static spi_slave_transaction_t transaction;

static void IRAM_ATTR offered(spi_slave_transaction_t *t) {
    (void)t;
    level ^= 1;
    gpio_ll_set_level(&GPIO, PIN_READY, level);
}

static bool start(void) {
    if (open) return true;
    const gpio_config_t ready = {.pin_bit_mask = 1ull << PIN_READY, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&ready);
    gpio_set_level(PIN_READY, level); /* after a stop, no change: the host would count it as a block */
    const spi_bus_config_t bus = {
        .mosi_io_num = -1, .miso_io_num = PIN_DATA, .sclk_io_num = PIN_CLOCK, .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = SPI_OUT_BLOCK,
    };
    /* Mode 1: this chip's DMA needs the data to change on the first edge, not before it. */
    const spi_slave_interface_config_t slave = {.mode = 1, .spics_io_num = PIN_SELECT, .queue_size = 1, .post_setup_cb = offered};
    gpio_set_pull_mode(PIN_SELECT, GPIO_PULLUP_ONLY);
    open = spi_slave_initialize(SPI3_HOST, &bus, &slave, SPI_DMA_CH_AUTO) == ESP_OK;
    if (open) gpio_set_pull_mode(PIN_SELECT, GPIO_PULLUP_ONLY);
    return open;
}

static void stop(void) {
    if (open) spi_slave_free(SPI3_HOST);
    open = false;
}

bool spi_out_available(void) { return start(); }

bool spi_out_offer(void *block, uint32_t seq, uint32_t bytes, uint32_t crc) {
    if (!start()) return false;
    header_t *h = block;
    *h = (header_t){.seq = seq, .bytes = bytes, .crc = crc, .check = 0x31425053u ^ seq ^ bytes ^ 0x5a5aa5a5u};
    memcpy(h->magic, "SPB1", 4);
    transaction = (spi_slave_transaction_t){.length = SPI_OUT_BLOCK * 8, .tx_buffer = block};
    return spi_slave_queue_trans(SPI3_HOST, &transaction, 0) == ESP_OK;
}

int spi_out_wait(unsigned ms) {
    spi_slave_transaction_t *done;
    if (spi_slave_get_trans_result(SPI3_HOST, &done, pdMS_TO_TICKS(ms)) != ESP_OK) {
        stop(); /* the block is still loaded: only a fresh start gets rid of it */
        return -1;
    }
    return done->trans_len >= SPI_OUT_BLOCK * 8;
}

/* Known data for the wires: 32-bit words, word k of an endless ring of 200 KiB being k * 2654435761. */
void spi_out_test(uint8_t *block, unsigned kib) {
    enum { RING = 200 * 1024 };
    char h[128];
    uint32_t left = kib * 1024, at = 0, seq = 0, cut = 0;
    bool timeout = false;
    if (!start()) {
        burst_serial_send("ERR spi\n", 8);
        return;
    }
    snprintf(h, sizeof(h), "SPITEST {\"kib\":%u,\"mode\":1,\"spi\":%u,\"ring\":%u}\n", kib, SPI_OUT_BLOCK, RING);
    burst_serial_send(h, strlen(h));
    const int64_t t0 = esp_timer_get_time();
    while (left && !timeout && !burst_serial_stop_requested()) {
        const uint32_t n = left > SPI_OUT_PAYLOAD ? SPI_OUT_PAYLOAD : left;
        uint32_t *w = (uint32_t *)(block + sizeof(header_t));
        for (uint32_t k = 0; k < n / 4; k++) w[k] = (at + k) % (RING / 4) * 2654435761u;
        int r = spi_out_offer(block, seq, n, 0) ? spi_out_wait(1000) : -1;
        if (r < 0) timeout = true;
        else if (!r) cut++;
        else {
            seq++;
            at = (at + n / 4) % (RING / 4);
            left -= n;
        }
    }
    snprintf(h, sizeof(h), "SPITESTEND {\"us\":%lld,\"blocks\":%" PRIu32 ",\"cut\":%" PRIu32 ",\"timeout\":%d}\n",
             (long long)(esp_timer_get_time() - t0), seq, cut, timeout);
    burst_serial_send(h, strlen(h));
}
