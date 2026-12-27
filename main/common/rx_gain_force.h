#pragma once
#include <stdbool.h>
#include <stdint.h>

extern void esp_rom_delay_us(uint32_t us);

/* The gain-force signal crosses into the receiver clock domain. A pair of
 * back-to-back MMIO writes is not a reliable low/high pulse, especially when
 * reapplying the same index. Keep it low, then allow the selected gain to settle.
 * The caller must have stopped capture; set_gain is the target's PHY API. */
static inline void rx_gain_force(void (*set_gain)(unsigned, unsigned), bool manual, unsigned index) {
    if (manual) {
        set_gain(0, index);
        esp_rom_delay_us(2);
    }
    set_gain(manual, index);
    if (manual) esp_rom_delay_us(2);
}

/* The forced index can read back correctly while the analog gain is stale.
 * Force a change in bits 24..31 with bit 23 held high across both writes.
 * Index zero needs an upward step to stay inside the calibrated table. */
static inline void rx_gain_reload(uint32_t reg, unsigned index) {
    unsigned other = index ? index - 1u : 1u;
    uint32_t held = (REG_READ(reg) & 0x00ffffffu) | (1u << 23);
    REG_WRITE(reg, held | (other << 24));
    esp_rom_delay_us(2);
    REG_WRITE(reg, held | (index << 24));
    esp_rom_delay_us(2);
}
