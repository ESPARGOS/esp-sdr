# `REC`: gap-free recording (ESP32-C5)

`CAP16` fills 16,380 samples of SRAM, stops, and then spends about 45 ms on USB, so it hears 2 to 8 % of the time. `REC` never
stops the receiver. It drops the silence on the chip, keeps what is left in PSRAM and sends it over native USB meanwhile.

It needs a C5 with PSRAM (tested with an 8 MB ESP32-C5HR8) and the native USB port. `CAPS` lists `REC` when it is available.

## Commands

| Command | Meaning |
| --- | --- |
| `REC <ms> <rate_code> [squelch] [bits] [burst] [link]` | Record for `ms` milliseconds (0: until any byte from the host). `rate_code` 2 to 5: 20, 10, 8, 4 MS/s. `squelch`: tenths of a dB above the noise floor; 0 or none keeps everything. `bits`: 8 (default), or 4 at 8 and 4 MS/s, which takes half the room (10 MS/s is accepted, but a long signal loses about a third there). `burst` (needs a squelch): keep only about the first so many microseconds of each burst, rounded up to blocks of 64 samples; what is cut counts neither as kept nor as lost. `CAPS` lists `REC4` when `bits` and `burst` are known. `link`: 0 sends the frames over USB, 1 over SPI, 2 over SPI with data half a clock earlier. `CAPS` lists `SPI` when that is possible. |
| `SPITEST <KiB> <mode>` | Known data over SPI, without the radio. Mode 1 and 2 as `link`. 3: the chip clocks itself on three unwired pins (GPIO0, 1, 23) and compares. Ends with `SPITESTEND {json}`; any byte from the host stops it. |
| `USBTEST <KiB> <mode>` | Speed test. Mode 0: the normal reply path. 1: LL write call without flushes. 2: register writes. |
| `MEM?` | Free internal RAM, PSRAM and FIFO size, as JSON |

Tuning, gain and bandwidth stay as set. Any byte from the host ends a recording early.

## Reply

1. `REC {json}` with `mhz`, `hz`, `ms`, `squelch_db`, `floor_dbfs`, `dc` (10-bit units), `bits`, `burst_us`, `spi` (bytes a block, 0 over USB) and `fifo` (bytes).
2. Binary frames.
3. `RECEND {json}`.

| Offset | Bytes | Frame field (little-endian) |
| --- | --- | --- |
| 0 | 4 | ASCII `IQR1` |
| 4 | 4 | Frame sequence; frames dropped because the FIFO was full count too |
| 8 | 8 | Index of the first sample since the start of the run |
| 16 | 2 | Samples in the frame |
| 18 | 1 | Gain index of the first sample |
| 19 | 1 | Bit 0: samples before this frame were lost, not merely quiet |
| 20 | 4 | Sum of the payload's 32-bit words |
| 24 | 4 | Samples lost so far |
| 28 | 4 | Spare |
| 32 | 2N | int8 I, −Q pairs, as `CAP16` sends them |

With 4 bits the magic is `IQR4`, and bytes 32 to 63 hold the scale of each block of 64 samples (unused ones are 0), included in the sum.
The payload follows, one byte a sample: I in the low half, −Q in the high half. A code c from 0 to 15 in a block of scale k stands for
(c − 7.5) · 2 · 2^(k/2) + `dc`, in 10-bit units; divide by 4 for the units of the 8-bit samples.

`RECEND`: `status` is `ok`, `late` (a bank switch came too late), `start` or `end` (a sample is missing at a switch) `host` (nobody read for
3 s), `stall` (the receiver stood still) or `dma` (a transfer never ended). `samples` is the length of the run (the last 128 to 191 samples received are held back for the squelch and not counted), `kept` what passed the squelch, `lost` what passed but could not be stored, `unfinished` how many
halves ran out of CPU time, `dma_retries` how many transfers were started again after 0.5 ms, `kcycles` where the
processing time went, in thousands of cycles: idle, squelch, selection, packing with storing, USB.

## SPI

USB carries about 1 MB/s. With `link` 1 or 2 the frames go out over SPI instead, while the replies stay on USB. The chip is the slave (SPI2,
mode 0): clock GPIO8, data out GPIO9, select GPIO10, ready GPIO24 (D8, D9, D10 and D5 on a Seeed XIAO). The pins are only driven during a
recording or test. The DMA reads the PSRAM FIFO directly.

Every change of level on the ready line means that one block waits. The host then clocks exactly 16,384 bytes with one select:

| Offset | Bytes | Block field (little-endian) |
| --- | --- | --- |
| 0 | 4 | ASCII `SPB1` |
| 4 | 4 | Block number, from 0 |
| 8 | 4 | Payload bytes; the rest of the block is filler |
| 12 | 4 | Exclusive or of the three words above and `0x5a5aa5a5` |
| 16 | 16 | Spare |
| 32 | up to 16,352 | Frames, as over USB; they run on from block to block |

A block that isn't full goes out 20 ms after the last one. If the host stops early, the same bytes are offered again under the same
number. `RECEND` comes over USB once every block has been fetched, with `spi_blocks`, `spi_cut` (stopped early) and `spi_starved` (the DMA
fell behind the clock).

## How it works

- The dump engine writes a circular buffer of 16,384 samples. The memory behind it is swapped between two SRAM banks every 8192 samples,
  so one half is processed while the other fills.
- Marker words around every switch locate the exact last and first sample of each half. Each half has to start where the one before
  ended; otherwise the run stops with an error. So `ok` means that the sample numbering has no hidden gaps.
- A half is cut into blocks of 64 samples. Blocks over the squelch are kept, with two on either side. The floor is the 25th percentile
  of the block powers in a snapshot taken just before the run.
- Kept blocks are packed to 8 bits in place and go to a FIFO in PSRAM by DMA. If it is full, frames are dropped and counted.
- With 4 bits, each block's step size follows its largest value, in steps of 3 dB at 4 MS/s and
  6 dB at the faster rates, so a weak burst on its own keeps most of its
  detail. The rounding noise is about 20 dB below a block's strongest signal (15 dB for the weakest ones), against 20 to 48 dB with 8 bits:
  something weak beside something strong suffers most.
- Interrupts are off during a run, and the heap in the lent SRAM block is out of reach. Everything needed lives below `0x40820000`: in the
  scratch memory of `SPEC`, and in IRAM.
- The Wi-Fi MAC's reception is off during a run: its receive buffers and their descriptors lie in the lent block. Without this, about 1 run in 20
  ended with a restart of the chip (a broken heap).

## Measured

On a Seeed XIAO ESP32-C5 at 5731 MHz, 25 December 2026:

| Run | Result |
| --- | --- |
| 4, 8, 10 MS/s, no squelch, 0.1 s | no sample lost |
| 8 MS/s, no squelch, 0.5 s | no sample lost, FIFO 92 % full |
| 8 MS/s, 6 dB, 5 s of a TDMA audio link | 40.0 million samples, 2.48 million kept, none lost |
| 20 MS/s, 8 dB, 3 s | 60.0 million samples, 2.86 million kept, 1,984 lost |
| 4 bits, 8 MS/s, no squelch, 0.9 s | no sample lost |
| 4 bits, 8 MS/s, 6 dB, 5 s of the same link playing music | 11.2 million kept, none lost; with 8 bits 4.7 million lost |
| 4 bits, 4 MS/s, 6 dB, first 580 µs of each burst, 60 s | 42.9 million kept, none lost, 760 kB/s, FIFO at most 11 KB |
| 4 bits, 10 MS/s, no squelch | a third lost: too little CPU time |
| USB: normal replies / LL call / register writes | 1.02 / 0.76 / 1.01 MB/s |

Over SPI at 33 MHz to a Raspberry Pi 5, 4 MS/s with 4 bits and no squelch loses nothing in 10 s. Two limits: 10 MS/s without a squelch loses
about a fifth of the samples while SPI is sending (none over USB, 0.1 s), and 20 MS/s with a squelch loses about 0.1 % either way.

40 MS/s was tried and left out: a half lasts 205 µs, the squelch alone takes a good part of it, and PSRAM takes only about 33 MB/s
(16 million samples a second). Runs kept nothing or ended with `late`.
