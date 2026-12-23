# ESP32-2432S028R CYD display

The `esp32-cyd` firmware profile runs the original ESP32 receiver as a
standalone instrument on the common 2.8-inch CYD board with an ILI9341 panel.
Other ESP32 profiles keep their existing host-controlled behavior.

## Build and use

Build the profile using the same pinned ESP-IDF environment as the `esp32`
profile:

```sh
tools/build_firmware.py --profile esp32-cyd --version <commit-or-tag>
```

The default pin mapping is display MOSI GPIO13, clock GPIO14, chip select
GPIO15, data/command GPIO2, backlight GPIO21, and no separate reset pin. The
touch controller uses its dedicated bit-banged pins: clock GPIO25, MOSI GPIO32,
MISO GPIO39, chip select GPIO33, and active-low IRQ GPIO36. Display pins can
be changed in `menuconfig` under **ESP-SDR CYD display**. The display option
is limited to the original ESP32 target.

On first boot, touch the three crosses to calibrate the resistive panel; the
calibration is saved in NVS. The receiver then starts sampling and drawing a
local spectrum automatically, targeting up to 10 display updates per second.
Plot pixels are sent in six-row SPI batches to reduce transaction overhead.
Tap the left or right side of the home screen to tune down or up by the
selected step. Tap **Settings** to choose a tuning step (1, 5, 10, 25, or
50 MHz), switch between automatic and manual gain, and adjust manual gain.
The spectrum is a relative-level view and does not imply calibrated gain or
dBm. The CYD build does not start the host serial command/stream protocol.

## Integration plan

1. **Standalone controls (implemented):** local capture/FFT, touch tuning,
   tuning-step selection, gain mode, and a compact spectrum view.
2. **Full spectrum-analyzer UI (todo):** add persistent sweep/hold behavior,
   calibrated frequency and level scales, markers, and analyzer settings.
   Measure CPU, memory, and capture impact on the actual CYD hardware before
   enabling additional processing or UI features by default.
