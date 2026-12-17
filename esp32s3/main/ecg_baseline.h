#pragma once

#include "board_config.h"
#include "ecg_pipeline.h"

enum {
    ECG_BASELINE_WINDOW = 2 * ECG_BASELINE_MEDIAN_RADIUS + 1,
    ECG_BASELINE_DELAY = ECG_BASELINE_MEDIAN_RADIUS + ECG_BASELINE_MEAN_RADIUS,
};

typedef struct {
    ecg_result_t result;
    uint32_t segment;
    int32_t median;
} ecg_baseline_point_t;

typedef struct {
    ecg_baseline_point_t points[ECG_BASELINE_WINDOW];
    uint8_t order[ECG_BASELINE_WINDOW];
    unsigned next;
    unsigned count;
    uint32_t segment;
    uint32_t last_valid;
    bool connected;
} ecg_baseline_t;

void ecg_baseline_init(ecg_baseline_t *filter);

// Delays the complete result so status, BPM and peak positions follow the trace.
// Returns false until ECG_BASELINE_DELAY future samples are available.
bool ecg_baseline_push(ecg_baseline_t *filter, const ecg_result_t *input, ecg_result_t *output);
