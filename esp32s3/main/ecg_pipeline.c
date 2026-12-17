#include "ecg_pipeline.h"
#include "board_config.h"

_Static_assert(ECG_DISPLAY_NOTCH_HZ > 0 && 2 * ECG_DISPLAY_NOTCH_HZ < ECG_SAMPLE_HZ,
               "The display notch frequency must be below Nyquist");
_Static_assert(ECG_DISPLAY_LOWPASS_HZ > 0 && 2 * ECG_DISPLAY_LOWPASS_HZ < ECG_SAMPLE_HZ,
               "The display low-pass frequency must be below Nyquist");

void ecg_pipeline_init(ecg_pipeline_t *pipeline)
{
    pipeline->pending_signal = ECG_SIGNAL_STARTING;
    pipeline->last_clip = 0;
    ecg_qrs_init(&pipeline->qrs, ECG_SAMPLE_HZ, BOARD_ADS1115_CODES_PER_MV);
    ecg_filter_init(&pipeline->filter, ECG_SAMPLE_HZ, ECG_DISPLAY_NOTCH_HZ, ECG_DISPLAY_NOTCH_Q,
                    ECG_DISPLAY_LOWPASS_HZ, ECG_DISPLAY_SPIKE_STEP_CODES,
                    ECG_DISPLAY_SPIKE_NEIGHBORS_CODES);
}

bool ecg_pipeline_push(ecg_pipeline_t *pipeline, uint32_t sequence, int16_t raw,
                       ecg_signal_t signal, ecg_result_t *result)
{
    const bool live = signal == ECG_SIGNAL_LIVE;
    const bool clipped = live && (raw <= ECG_DISPLAY_RAIL_LOW_CODE || raw >= ECG_DISPLAY_RAIL_HIGH_CODE);
    const ecg_wave_sample_t input = {
        .sequence = sequence,
        .code = raw,
        .valid = (live || signal == ECG_SIGNAL_SIMULATION) && !clipped,
    };
    *result = (ecg_result_t){.signal = pipeline->pending_signal};
    // Keep plotting recovered codes during the warning, but inhibit detection.
    if (clipped) {
        pipeline->last_clip = sequence;
        signal = ECG_SIGNAL_INPUT_CLIP;
    } else if (live && result->signal == ECG_SIGNAL_INPUT_CLIP &&
               sequence - pipeline->last_clip < ECG_DISPLAY_CLIP_HOLD_SAMPLES) {
        signal = ECG_SIGNAL_INPUT_CLIP;
    }
    pipeline->pending_signal = signal;
    int32_t detector_code = 0;
    if (!ecg_filter_push(&pipeline->filter, input, &result->wave, &detector_code)) {
        return false;
    }

    if (result->signal == ECG_SIGNAL_LIVE || result->signal == ECG_SIGNAL_SIMULATION) {
        ecg_wave_sample_t detector = result->wave;
        detector.code = detector_code;
        result->beat = ecg_qrs_push(&pipeline->qrs, detector, &result->peak_sequence);
        result->bpm = ecg_qrs_bpm(&pipeline->qrs, result->wave.sequence);
        if (pipeline->qrs.state.noisy) {
            result->signal = ECG_SIGNAL_NOISY;
        }
    } else if ((result->signal == ECG_SIGNAL_LEADS_OFF || result->signal == ECG_SIGNAL_INPUT_CLIP) &&
               pipeline->qrs.state.primed) {
        ecg_qrs_reset(&pipeline->qrs);
    }
    return true;
}
