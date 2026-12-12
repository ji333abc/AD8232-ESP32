#pragma once

#include <stddef.h>
#include "board_config.h"

static inline int16_t ecg_simulated_raw(uint32_t sequence)
{
    // P/QRS/T timing from the STM32 ECG_SimSample template.
    static const struct {
        uint16_t phase;
        int32_t offset_uv;
    } shape[] = {
        {0, 0}, {100, 0}, {145, 43750}, {190, 0}, {270, 0}, {295, -56250},
        {320, 343750}, {345, -100000}, {380, 0}, {460, 0}, {545, 93750}, {650, 0}, {1000, 0},
    };

    const uint32_t samples_per_minute = 60u * ECG_SAMPLE_HZ;
    const uint64_t phase_numerator = (uint64_t)(sequence - 1) * ECG_SIM_BPM;
    const int32_t phase = (phase_numerator % samples_per_minute) * 1000u / samples_per_minute;
    for (size_t i = 1; i < sizeof(shape) / sizeof(shape[0]); ++i) {
        if (phase <= shape[i].phase) {
            const int32_t elapsed = phase - shape[i - 1].phase;
            const int32_t span = shape[i].phase - shape[i - 1].phase;
            const int32_t change_uv = shape[i].offset_uv - shape[i - 1].offset_uv;
            const int32_t offset_uv = shape[i - 1].offset_uv + change_uv * elapsed / span;
            return (int16_t)(offset_uv * BOARD_ADS1115_CODES_PER_MV / 1000);
        }
    }
    return 0;
}
