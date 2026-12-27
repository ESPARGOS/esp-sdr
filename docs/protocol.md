# Serial protocol

All burst firmware speaks the same line-based protocol over native USB or
UART0 (2 Mbaud, 8N1, no flow control). Send ASCII commands terminated by
`\n`; every command gets exactly one text reply line, and some replies are
followed by binary data. Errors start with `ERR`.

## Session

| Command | Reply | Notes |
| --- | --- | --- |
| `SYNC <nonce>` | `SYNC <nonce>` | Resynchronize after an interrupted transfer. |
| `INFO` | e.g. `S3SDR 6 burst 16380` | Family, protocol version, mode, maximum capture length. |
| `CAPS` | `CAPS <flags...>` | Optional features this firmware supports. |
| `VERSION?` | `VERSION {json}` | Git revision and build time, see [firmware-version.md](firmware-version.md). |
| `TRANSPORT?` | `TRANSPORT USB 0` or `TRANSPORT UART <baud>` | The interface this command arrived on. |
| `RELEASE` | `OK` | Give up the receiver lease. |

Only one client controls the radio at a time. The first command takes the
lease; a client on the other interface gets `ERR busy` until `RELEASE` or
five seconds of silence. Read each reply completely before sending the next
command.

Opening some ports resets the board (UART bridges with DTR/RTS wired to
EN/BOOT, the S2's USB-OTG port, the S31's USB Serial/JTAG). Clients should
send `SYNC` and discard everything up to the echoed nonce before talking to
the firmware.

## Receiver settings

| Command | Notes |
| --- | --- |
| `FREQ <MHz>` | Whole MHz, 100–6000 (`RANGE?`). Accepting a frequency does not guarantee PLL lock. |
| `LIMITS?` | `LIMITS {"gain":[min,max,step],"bandwidth":[min,max,step,default]\|null,"rates":[...],"bits":[...]}` |
| `GAIN HARDWARE` / `GAIN MANUAL <index>` / `GAIN?` | Hardware AGC is the default. Indices are PHY table entries, not dB. |
| `BANDWIDTH <MHz>` | Approximate analog bandwidth; `0` selects the widest setting. |
| `GPIO?` / `GPIO <pin> <Z\|0\|1>` | Spare GPIO outputs, e.g. for antenna switches. See [rx-controls.md](rx-controls.md#gpio-outputs). |

Details on gain, bandwidth, calibration and extended tuning are in
[rx-controls.md](rx-controls.md).

## Captures

`CAP16 <samples> <rate>` and `CAP20 <samples> <rate>` return samples as
`(I, -Q)` pairs. Both components are signed two's complement integers.

**Q is negated in the transmitted samples.** Negate the second component
when decoding to obtain standard `(I, Q)` samples.

| Format | Bits per sample | I | -Q |
| --- | --- | --- | --- |
| `CAP16` | 16 | First byte, signed 8-bit | Second byte, signed 8-bit |
| `CAP20` | 20 | Bits 0–9, signed 10-bit | Bits 10–19, signed 10-bit |

`CAP20` samples are packed consecutively, LSB first, with no padding between
samples. The reply is

```text
DATA <samples> <crc32-hex> <capture-microseconds>
```

followed by exactly `ceil(samples * bits * 2 / 8)` bytes. Check the CRC32
(zlib polynomial) before using the data. Only use rates listed in `LIMITS?`:

| Rate code | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| MS/s | 80 | 40 | 20 | 10 | 8 | 4 | 16 | 32 | 10.667 | 6.4 |

A capture is a single burst; there are gaps between captures.

### Capture start phase

When `CAPS` includes `CAPPHASE`, the start of each `CAP16`/`CAP20` capture
and each `RXRUN` repeat can be placed on a 1 ms grid of the board's
microsecond timer (times that are multiples of 1000 µs, from the same crystal
as the firmware's 1 ms tick):

| Command | Reply | Notes |
| --- | --- | --- |
| `CAPPHASE?` | `CAPPHASE OFF`, `CAPPHASE FIXED <µs>` or `CAPPHASE RANDOM` | Current mode. |
| `CAPPHASE OFF` | `OK` | Default. The capture starts as soon as the command is read. |
| `CAPPHASE FIXED <µs>` | `OK` | Trigger the capture `<µs>` (0–999) after a grid point. |
| `CAPPHASE RANDOM` | `OK` | A new uniformly random offset (0–999 µs) for every capture. |

Anything else starting with `CAPPHASE` is answered with `ERR capphase_args`.
The mode lasts until the board restarts, so send it again after opening a
port that resets the board.

Commands are read on the firmware's 1 ms tick, so with `OFF` every burst
starts at the same, unknown phase of the board's clock, and a signal that
repeats every whole number of milliseconds lands at the same sample in every
burst. `RANDOM` spreads the start evenly over the millisecond; `FIXED` lets
the host choose it.

The board uses a 1 µs timer and normally waits up to about 1 ms for the
requested offset. It disables interrupts for the final few microseconds
before triggering. If it misses the target, it retries at the same offset
on a later millisecond, even in `RANDOM` mode. After four missed attempts
the board replies `ERR capture_timeout` and stops the current capture or
`RXRUN` sequence. Each new capture gets its own four attempts.

On the C5 the trigger happens inside the vendor `adctrig()`
routine, so there the offset applies to that call and the routine's own
latency is added; each aligned capture is also preceded by a short
throwaway capture that loads `adctrig()` into the cache, and a `FIXED`
offset in the first ~25 µs after the RTOS tick can start a few
microseconds late, because the tick interrupt runs first. `SPEC` and the continuous modes are not affected.

The [S3 continuous stream](iq-stream.md) also sends `(I, -Q)` pairs.
The separate [S31 streaming firmware](s31-streaming.md#iq-packets) sends
`(I, Q)` pairs.

## Streaming modes

- On-chip spectra (`SPEC`, all chips): [spectrum.md](spectrum.md)
- Continuous decimated I/Q on the S3 (`IQS`): [iq-stream.md](iq-stream.md)
- Continuous I/Q over Ethernet/USB on the S31 (separate firmware): [s31-streaming.md](s31-streaming.md)
