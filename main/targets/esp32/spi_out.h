/* SPI slave output for snapshots of the original ESP32. Wiring: GPIO18 clock, GPIO19 data out, GPIO5 select, GPIO4 ready. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define SPI_OUT_HEADER  32u
#define SPI_OUT_PAYLOAD 32768u
/* Bytes the host clocks per block, always all of them. The last eight are filler: a host that takes each bit one edge late, for
 * speed, still gets the payload's last one. */
#define SPI_OUT_BLOCK   (SPI_OUT_HEADER + SPI_OUT_PAYLOAD + 8u)

bool spi_out_available(void);
/* Put a header into the first SPI_OUT_HEADER bytes of `block`, whose payload follows them, and offer it to the host. */
bool spi_out_offer(void *block, uint32_t seq, uint32_t bytes, uint32_t crc);
/* 1: the host took the whole block. 0: only a part. -1: it never came. */
int spi_out_wait(unsigned ms);
/* SPITEST <KiB> 1 */
void spi_out_test(uint8_t *block, unsigned kib);
