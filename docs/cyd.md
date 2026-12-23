# ESP32-2432S028R CYD display

The `esp32-cyd` firmware profile runs the original ESP32 receiver as a
standalone instrument on the common 2.8-inch CYD board with an ILI9341 panel.
Other ESP32 profiles keep their existing host-controlled behavior.

![CYD](/docs/CYD.jpg)  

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
local spectrum and waterfall automatically, targeting up to 10 display
updates per second. The enlarged spectrum and waterfall use most of the
screen, with frequency ticks along the horizontal axis and no plot captions
or vertical-axis label. Plot pixels are sent in six-row SPI batches and each
FFT adds one waterfall row. The default sample rate is 40 MS/s; the analyzer
can select 256-2048 FFT bins, 16/40/80 MS/s sampling, 1/5/10/25/50 MHz tuning
steps, waterfall on/off, 20-50 dB display
range, and automatic or manual gain. Settings and touch calibration persist
in NVS.

Tap the bottom left/right controls to tune by the selected step; **Settings**
opens the configuration screen. Within settings, tap the left/right half of a
row to decrement/increment. **Reset defaults** restores the 2412 MHz starting
frequency and basic analyzer settings after confirmation; it does not erase
touch calibration. The waterfall wraps after filling its display height. The
spectrum is a relative-level view and does not imply calibrated gain or dBm.
The CYD build does not start the host serial command/stream protocol.

## Integration plan

1. **Standalone analyzer (implemented):** local capture/FFT, touch tuning,
   configurable FFT/rate/gain/range, persistent settings, and live spectrum
   plus waterfall.
2. **Analyzer refinements (todo):** touchable frequency markers, calibrated
   level scales, and configurable waterfall palette/time span. Measure CPU,
   memory, and capture impact on the actual CYD hardware before enabling
   additional processing by default.
> Done  
