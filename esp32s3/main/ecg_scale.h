#pragma once

#include "board_config.h"

// LCD magnification only. Keep the codes used by the detector and /wave intact.
static inline unsigned ecg_lcd_gain(unsigned previous, unsigned valid_samples, int32_t peak)
{
    if (valid_samples < 2 * ECG_SAMPLE_HZ) {
        return 1;
    }
    // Enter a higher gain with headroom. Back off immediately if a larger
    // peak would occupy more than 70 of the 78 pixels above the center line.
    if (peak <= (previous == 16 ? 70 : 45) * ECG_DISPLAY_CODES_PER_PIXEL / 16) {
        return 16;
    }
    if (peak <= (previous >= 4 ? 70 : 45) * ECG_DISPLAY_CODES_PER_PIXEL / 4) {
        return 4;
    }
    return 1;
}

static inline int ecg_lcd_offset(int32_t code, unsigned gain)
{
    const int32_t scaled = code * (int32_t)gain;
    const int half = ECG_DISPLAY_CODES_PER_PIXEL / 2;
    return (scaled + (scaled < 0 ? -half : half)) / ECG_DISPLAY_CODES_PER_PIXEL;
}
