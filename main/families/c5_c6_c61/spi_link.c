/* SPI slave output, driven by registers and polled: it runs while the recorder keeps interrupts masked.
 *
 * SPI2's transmit DMA reads the PSRAM FIFO itself, so the CPU only builds a descriptor chain per 16 KiB block. The ready line
 * changes level each time a block is waiting. A level alone would be ambiguous: the host could still see the last block's. */
#include "spi_link.h"
#include <string.h>
#include "driver/gpio.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "hal/ahb_dma_ll.h"
#include "hal/gpio_ll.h"
#include "hal/spi_ll.h"
#include "soc/spi_periph.h"

/* Seeed XIAO ESP32-C5: D8, D9, D10, D5. None is a strapping, USB, flash or UART0 pin. */
enum { PIN_CLOCK = 8, PIN_DATA = 9, PIN_SELECT = 10, PIN_READY = 24 };
/* The self-test's: D1, D4, D0. Never the wired ones, which the host drives. */
enum { SELF_CLOCK = 0, SELF_DATA = 23, SELF_SELECT = 1 };

static gdma_channel_handle_t channel;
static int ch = -1;

bool spi_link_available(void) { return ch >= 0; }

bool spi_link_init(void) {
    gdma_channel_alloc_config_t cfg = {0};
    if (gdma_new_ahb_channel(&cfg, &channel, NULL) != ESP_OK) return false;
    gdma_transfer_config_t transfer = {.max_data_burst_size = 32, .access_ext_mem = true};
    gdma_strategy_config_t strategy = {0};
    int id;
    if (gdma_connect(channel, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_SPI, 2)) != ESP_OK ||
        gdma_config_transfer(channel, &transfer) != ESP_OK || gdma_apply_strategy(channel, &strategy) != ESP_OK ||
        gdma_get_group_channel_id(channel, NULL, &id) != ESP_OK)
        return false;
    ch = id;
    return true;
}

static void pin(int number, gpio_mode_t mode, bool pull_up) {
    const gpio_config_t c = {.pin_bit_mask = 1ull << number, .mode = mode, .pull_up_en = pull_up};
    gpio_config(&c);
}

void spi_link_open(spi_link_t *l, bool early, bool self) {
    *l = (spi_link_t){.self = self};
    const int clock = self ? SELF_CLOCK : PIN_CLOCK, data = self ? SELF_DATA : PIN_DATA, select = self ? SELF_SELECT : PIN_SELECT;
    PERIPH_RCC_ATOMIC() {
        spi_ll_enable_bus_clock(SPI2_HOST, true);
        spi_ll_reset_register(SPI2_HOST);
        spi_ll_enable_clock(SPI2_HOST, true);
    }
    spi_dev_t *hw = &GPSPI2;
    spi_ll_set_clk_source(hw, SPI_CLK_SRC_DEFAULT);
    spi_ll_slave_init(hw);
    spi_ll_set_tx_lsbfirst(hw, false);
    spi_ll_set_rx_lsbfirst(hw, false);
    spi_ll_slave_set_mode(hw, 0, true);
    hw->slave.rsck_data_out = early;
    spi_ll_enable_mosi(hw, false);
    spi_ll_enable_miso(hw, true);

    if (self) {
        gpio_set_level(select, 1);
        gpio_set_level(clock, 0);
    } else {
        gpio_set_level(PIN_READY, 0);
        pin(PIN_READY, GPIO_MODE_OUTPUT, false);
    }
    pin(clock, self ? GPIO_MODE_INPUT_OUTPUT : GPIO_MODE_INPUT, false);
    pin(select, self ? GPIO_MODE_INPUT_OUTPUT : GPIO_MODE_INPUT, true);
    pin(data, self ? GPIO_MODE_INPUT_OUTPUT : GPIO_MODE_OUTPUT, false);
    gpio_set_drive_capability(data, GPIO_DRIVE_CAP_2);
    const spi_signal_conn_t *s = &spi_periph_signal[SPI2_HOST];
    esp_rom_gpio_connect_in_signal(clock, s->spiclk_in, false);
    esp_rom_gpio_connect_in_signal(select, s->spics_in, false);
    esp_rom_gpio_connect_out_signal(data, s->spiq_out, false, false);
}

static dma_descriptor_t *chain(dma_descriptor_t *d, const uint8_t *from, uint32_t bytes) {
    for (; bytes; d++) {
        const uint32_t n = bytes > 4064 ? 4064 : bytes;
        *d = (dma_descriptor_t){.dw0 = {.size = n, .length = n, .owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA}, .buffer = (void *)from, .next = d + 1};
        from += n;
        bytes -= n;
    }
    return d;
}

void spi_link_arm(spi_link_t *l, const uint8_t *ring, uint32_t size, uint32_t at, uint32_t bytes) {
    l->bytes = bytes;
    memcpy(l->h.magic, "SPB1", 4);
    l->h.seq = l->seq;
    l->h.bytes = bytes;
    l->h.check = 0x31425053u ^ l->seq ^ bytes ^ 0x5a5aa5a5u;
    dma_descriptor_t *d = chain(l->d, (const uint8_t *)&l->h, sizeof(l->h));
    const uint32_t first = bytes > size - at ? size - at : bytes;
    d = chain(d, ring + at, first);
    d = chain(d, ring, bytes - first);
    d = chain(d, ring, SPI_LINK_PAYLOAD - bytes); /* filler: the length never changes, so the DMA never runs dry */
    d[-1].next = NULL;
    d[-1].dw0.suc_eof = 1;

    spi_dev_t *hw = &GPSPI2;
    spi_ll_slave_reset(hw);
    ahb_dma_ll_tx_reset_channel(&AHB_DMA, ch);
    spi_ll_dma_tx_fifo_reset(hw);
    spi_ll_cpu_tx_fifo_reset(hw);
    spi_ll_outfifo_empty_clr(hw);
    spi_ll_dma_tx_enable(hw, true);
    __asm__ volatile("fence rw, rw" ::: "memory");
    ahb_dma_ll_tx_set_desc_addr(&AHB_DMA, ch, (uint32_t)l->d);
    ahb_dma_ll_tx_start(&AHB_DMA, ch);
    spi_ll_clear_int_stat(hw);
    spi_ll_user_start(hw);
    l->armed = true;
    if (l->self) return;
    l->ready = !l->ready;
    gpio_ll_set_level(&GPIO, PIN_READY, l->ready);
}

int spi_link_poll(spi_link_t *l) {
    spi_dev_t *hw = &GPSPI2;
    if (!l->armed || !spi_ll_usr_is_done(hw)) return SPI_LINK_WAITING;
    l->armed = false;
    if (spi_ll_get_intr(hw, SPI_LL_INTR_OUT_EMPTY)) l->starved++;
    if (spi_ll_slave_get_rcv_bitlen(hw) + 1 < SPI_LINK_BLOCK * 8) { /* some chips count one bit less */
        l->cut++;
        return SPI_LINK_CUT;
    }
    l->seq++;
    return SPI_LINK_SENT;
}

void spi_link_close(spi_link_t *l) {
    ahb_dma_ll_tx_stop(&AHB_DMA, ch);
    ahb_dma_ll_tx_reset_channel(&AHB_DMA, ch);
    const spi_signal_conn_t *s = &spi_periph_signal[SPI2_HOST];
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, s->spiclk_in, false);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, s->spics_in, false);
    const int used[] = {l->self ? SELF_CLOCK : PIN_CLOCK, l->self ? SELF_DATA : PIN_DATA, l->self ? SELF_SELECT : PIN_SELECT,
                        l->self ? SELF_CLOCK : PIN_READY};
    for (unsigned j = 0; j < 4; j++) {
        esp_rom_gpio_connect_out_signal(used[j], SIG_GPIO_OUT_IDX, false, false);
        pin(used[j], GPIO_MODE_DISABLE, false);
    }
    PERIPH_RCC_ATOMIC() {
        spi_ll_enable_clock(SPI2_HOST, false);
        spi_ll_enable_bus_clock(SPI2_HOST, false);
    }
    l->armed = false;
}

void spi_link_clock_self(uint8_t *out, uint32_t bytes) {
    gpio_ll_set_level(&GPIO, SELF_SELECT, 0);
    for (uint32_t j = 0; j < bytes; j++) {
        unsigned x = 0;
        for (unsigned b = 0; b < 8; b++) {
            gpio_ll_set_level(&GPIO, SELF_CLOCK, 1);
            x = x << 1 | gpio_ll_get_level(&GPIO, SELF_DATA);
            gpio_ll_set_level(&GPIO, SELF_CLOCK, 0);
        }
        out[j] = x;
    }
    gpio_ll_set_level(&GPIO, SELF_SELECT, 1);
}
