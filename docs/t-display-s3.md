# LILYGO T-Display-S3 spectrum analyser

Power the standard **1.9-inch ST7789 LCD** board and hold it with USB on the left.
The analyser starts on its own. It uses the ESP32-S3 receiver and the two
physical buttons. No computer, touchscreen or external radio is needed.
The AMOLED, Pro and original ESP32 T-Display boards use different hardware.

![A live 2442 MHz spectrum and waterfall captured from a T-Display-S3](t-display-s3.png)

## Controls

| Button | Tap | Hold for about 0.7 seconds |
| --- | --- | --- |
| GPIO0 / BOOT | Tune down 5 MHz | Cycle through 80, 40 and 16 MHz spans |
| GPIO14 | Tune up 5 MHz | Freeze or resume the trace and waterfall |

The centre starts at **2442 MHz** and wraps between 2402 and 2482 MHz.
Tuning or changing span clears history and resumes live reception. Use BOOT
after startup. Holding it through reset selects the chip's download mode.

The cyan trace shows the strongest signal in each column during the latest
update. Amber dots retain peaks and decay by 0.5 dB per update. **PK** gives
the strongest bin's frequency in MHz and its level in dBFS. The trace runs
from 0 to −40 dBFS. The newest waterfall row appears at the top. Blue is
weak, then cyan, yellow, orange and white mark increasing power. At 15
updates per second the waterfall covers about 4.3 seconds.

The analyser uses hardware automatic gain and 1024-point Hann-windowed FFTs.
Each snapshot contains 12 transforms. The firmware combines multiple snapshots
per display update. There are gaps between captures, so brief bursts can be
missed. Levels are relative to digital full scale. Measuring absolute power in
dBm would require RF calibration. The span is the sampled bandwidth. The
[analogue filter](rx-controls.md) attenuates the edges, especially at 80 MHz.
DC correction can suppress a signal exactly at the centre. Tap a button to
move that frequency off centre.

## Use the original PC receiver

Connect the [ESP-SDR web viewer](https://espargos.net/espsdr/app/) as usual.
The LCD marks the last local trace **HOST** while the computer owns the radio.
Local buttons and updates pause. When the viewer sends `RELEASE` or the serial
lease expires after five seconds of inactivity, the board restarts the local
view with fresh history. USB and UART settings are independent of local tuning.
Simply powering the board by USB leaves the local analyser running.

## Build the board profile

Initialise the submodule with `git submodule update --init --recursive`.
Use the ESP-IDF revision pinned in [firmware-targets.json](../firmware-targets.json)
and activate the ESP-IDF environment. From the repository root, run

```sh
python tools/build_firmware.py --profile lilygo-t-display-s3 --version "$(git rev-parse HEAD)" --jobs 8
```

This exports a manifest and separate images under `artifacts/lilygo-t-display-s3`.
The exporter requires a fresh output directory. For incremental development
the equivalent ESP-IDF build is

```sh
idf.py -B build-lcd "-DIDF_TARGET=esp32s3" "-DSDKCONFIG=build-lcd/sdkconfig" "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults.esp32s3" "-DESP_SDR_T_DISPLAY_S3=ON" build
```

Use `idf.py -B build-lcd -p COM7 app-flash` only on a board with the same
ESP-SDR partition table (factory app at 0x10000). For a fresh board, back
up its firmware first and use `flash` instead of `app-flash` to install the
bootloader and partition table too. Substitute the board's actual port.

## Inspect a live display

Disconnect the viewer and allow the local view to resume. With pyserial
installed, run

```sh
python tools/tdisplay.py --port COM7 --png screen.png
```

The tool checks the framebuffer CRC, saves the native 320 × 170 pixels and
releases the serial lease. Omit `--png` for status only. `LCD?` returns the
driver error code (0 on success), local mode flag, centre MHz, span MHz,
freeze flag, frame count, successful snapshots and failed snapshots.
`LCDSHOT` returns `RGB565 320 170 <crc32>` followed by 108800 little-endian
bytes. It is unavailable when the host has reclaimed the RF buffers.

## Implementation

[LILYGO's pin map](https://github.com/Xinyuan-LilyGO/T-Display-S3#pinout)
and [ESP-IDF example](https://github.com/Xinyuan-LilyGO/LilyGo-Display-IDF/blob/master/main/display_s3.c)
define the eight-bit parallel bus, power enable, panel settings and 35-pixel
offset. The board profile excludes the display, buttons and battery sense
from remote GPIO writes. The LCD runs at a 10 MHz write clock.

The serial task runs local captures only outside a host lease. The first two
reserved RF banks hold the local framebuffer and trace state. Snapshots use
the third bank. A synchronous LCD command drains DMA before control returns
to the serial loop. Host ring operations can then use all three banks. The
local renderer reverses the [natural FFT order](spectrum.md#frequency-axis)
to put lower RF frequencies on the left.
