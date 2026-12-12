// Host-only entry point for replay_nstdb.py.
#include "board_config.h"
#include "ecg_pipeline.h"

_Static_assert(ECG_SAMPLE_HZ == 360, "NSTDB replay requires 360 Hz");

#ifdef _WIN32
__declspec(dllexport)
#endif
unsigned replay_peaks(const int16_t *raw, unsigned count, uint32_t *positions)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    unsigned peaks = 0;
    for (unsigned i = 0; i < count; ++i) {
        ecg_result_t result;
        if (ecg_pipeline_push(&pipeline, i + 1, raw[i], ECG_SIGNAL_LIVE, &result) && result.beat) {
            positions[peaks++] = result.peak_sequence - 1;
        }
    }
    return peaks;
}
