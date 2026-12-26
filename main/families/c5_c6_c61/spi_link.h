/* SPI slave output for the recorder (ESP32-C5): the host clocks fixed-size blocks straight out of the PSRAM FIFO.
 * See docs/recorder.md for the wiring and the block format. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "hal/dma_types.h"

#define SPI_LINK_BLOCK   16384u /* bytes the host clocks per transfer */
#define SPI_LINK_PAYLOAD (SPI_LINK_BLOCK - 32u)

typedef struct __attribute__((packed, aligned(4))) {
    char magic[4];  /* "SPB1" */
    uint32_t seq;   /* block number in this run, from 0; a repeated block keeps its number */
    uint32_t bytes; /* payload bytes that follow; the rest of the block is filler */
    uint32_t check; /* magic ^ seq ^ bytes ^ 0x5a5aa5a5 */
    uint32_t spare[4];
} spi_block_t;
_Static_assert(sizeof(spi_block_t) == 32, "SPI block header layout");

/* Lives with the caller, in memory that the radio never borrows. */
typedef struct {
    spi_block_t h;
    dma_descriptor_t d[14];
    uint32_t bytes, seq, cut, starved;
    bool armed, ready, self;
} spi_link_t;

enum { SPI_LINK_WAITING, SPI_LINK_SENT, SPI_LINK_CUT };

bool spi_link_init(void);
bool spi_link_available(void);
/* early: data changes half a clock sooner, for fast clocks. self: on three unwired pins, clocked by spi_link_clock_self(). */
void spi_link_open(spi_link_t *l, bool early, bool self);
/* Offer `bytes` (at most SPI_LINK_PAYLOAD) of the ring from offset `at`, and tell the host by toggling the ready line. */
void spi_link_arm(spi_link_t *l, const uint8_t *ring, uint32_t size, uint32_t at, uint32_t bytes);
/* SENT: the host has the block. CUT: it stopped early, so offer the same bytes again. */
int spi_link_poll(spi_link_t *l);
void spi_link_close(spi_link_t *l);
/* Play the host: clock `bytes` of the armed block into `out`. */
void spi_link_clock_self(uint8_t *out, uint32_t bytes);
