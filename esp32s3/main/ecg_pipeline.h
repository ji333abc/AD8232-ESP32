#pragma once

#include "ecg_qrs.h"

// Numeric values are part of the /wave protocol.
typedef enum {
    ECG_SIGNAL_STARTING,
    ECG_SIGNAL_LIVE,
    ECG_SIGNAL_SIMULATION,
    ECG_SIGNAL_LEADS_OFF,
    ECG_SIGNAL_ADC_ERROR,
    ECG_SIGNAL_INPUT_CLIP,
    ECG_SIGNAL_NOISY,
} ecg_signal_t;

typedef struct {
    ecg_filter_t filter;
    ecg_qrs_t qrs;
    ecg_signal_t pending_signal;
    uint32_t last_clip;
} ecg_pipeline_t;

typedef struct {
    ecg_wave_sample_t wave;
    ecg_signal_t signal;
    uint16_t bpm;
    bool beat;
    uint32_t peak_sequence;
} ecg_result_t;

void ecg_pipeline_init(ecg_pipeline_t *pipeline);

// The spike filter needs one point of lookahead. All fields describe the
// previous input, including on transitions to or from a fault. The display
// removes baseline drift separately, after QRS detection.
bool ecg_pipeline_push(ecg_pipeline_t *pipeline, uint32_t sequence, int16_t raw,
                       ecg_signal_t signal, ecg_result_t *result);
