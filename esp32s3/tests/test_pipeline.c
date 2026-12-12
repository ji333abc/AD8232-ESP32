#include <assert.h>
#include <math.h>

#include "ecg_pipeline.h"
#include "ecg_sim.h"

#ifdef NDEBUG
#error "Run pipeline tests with assertions enabled"
#endif

static int32_t filtered_peak(unsigned hz)
{
    ecg_pipeline_t pipeline;
    ecg_result_t result;
    ecg_pipeline_init(&pipeline);
    int32_t peak = 0;
    // Allow the 0.25 Hz baseline tracker to settle from a nonzero first sample.
    const unsigned settling = 4 * ECG_SAMPLE_HZ;
    for (unsigned i = 1; i <= settling + ECG_SAMPLE_HZ; ++i) {
        const float phase = 6.283185307179586f * hz * i / ECG_SAMPLE_HZ;
        const int16_t raw = (int16_t)lroundf(1000.0f * sinf(phase));
        if (ecg_pipeline_push(&pipeline, i, raw, ECG_SIGNAL_LIVE, &result) && i > settling) {
            assert(result.wave.valid);
            const int32_t magnitude = result.wave.code < 0 ? -result.wave.code : result.wave.code;
            peak = magnitude > peak ? magnitude : peak;
        }
    }
    return peak;
}

static void test_alignment(void)
{
    ecg_pipeline_t pipeline;
    ecg_result_t result;
    ecg_pipeline_init(&pipeline);
    assert(!ecg_pipeline_push(&pipeline, 1, 120, ECG_SIGNAL_LIVE, &result));
    assert(ecg_pipeline_push(&pipeline, 2, 0, ECG_SIGNAL_ADC_ERROR, &result));
    assert(result.wave.sequence == 1 && result.signal == ECG_SIGNAL_LIVE);
    assert(result.wave.valid && result.wave.code == 0);
    assert(ecg_pipeline_push(&pipeline, 3, 400, ECG_SIGNAL_LEADS_OFF, &result));
    assert(result.wave.sequence == 2 && result.signal == ECG_SIGNAL_ADC_ERROR);
    assert(!result.wave.valid && !result.beat && result.bpm == 0);
    assert(ecg_pipeline_push(&pipeline, 4, 120, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.sequence == 3 && result.signal == ECG_SIGNAL_LEADS_OFF);
    assert(!result.wave.valid && !result.beat && result.bpm == 0);
    assert(ecg_pipeline_push(&pipeline, 5, 120, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.sequence == 4 && result.wave.valid && result.signal == ECG_SIGNAL_LIVE);
}

static void test_clip_hold_and_wrap(void)
{
    ecg_pipeline_t pipeline;
    ecg_result_t result;
    ecg_pipeline_init(&pipeline);
    const uint32_t start = UINT32_MAX - 2;
    const uint32_t end = start + ECG_DISPLAY_CLIP_HOLD_SAMPLES;
    assert(!ecg_pipeline_push(&pipeline, start, ECG_DISPLAY_RAIL_HIGH_CODE, ECG_SIGNAL_LIVE, &result));
    assert(ecg_pipeline_push(&pipeline, end - 1, 100, ECG_SIGNAL_LIVE, &result));
    assert(!result.wave.valid && result.signal == ECG_SIGNAL_INPUT_CLIP && !result.bpm);
    assert(ecg_pipeline_push(&pipeline, end, 100, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.valid && result.signal == ECG_SIGNAL_INPUT_CLIP && !result.beat);
    assert(ecg_pipeline_push(&pipeline, end + 1, 100, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.sequence == end && result.signal == ECG_SIGNAL_LIVE);
}

static void test_spike_and_baseline(void)
{
    ecg_pipeline_t pipeline;
    ecg_result_t result;
    ecg_pipeline_init(&pipeline);
    assert(!ecg_pipeline_push(&pipeline, 1, 0, ECG_SIGNAL_LIVE, &result));
    assert(ecg_pipeline_push(&pipeline, 2, ECG_DISPLAY_SPIKE_STEP_CODES, ECG_SIGNAL_LIVE, &result));
    assert(ecg_pipeline_push(&pipeline, 3, 0, ECG_SIGNAL_LIVE, &result));
    assert(!result.wave.valid && result.wave.sequence == 2);
    assert(ecg_pipeline_push(&pipeline, ECG_SAMPLE_HZ, 5000, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.valid && result.wave.code == 0);
    assert(ecg_pipeline_push(&pipeline, ECG_SAMPLE_HZ + 1, 5000, ECG_SIGNAL_LIVE, &result));
    assert(result.wave.valid && result.wave.code == 0);
}

static void test_short_gap_during_learning(void)
{
    ecg_qrs_t qrs;
    ecg_qrs_init(&qrs, ECG_SAMPLE_HZ, BOARD_ADS1115_CODES_PER_MV);
    uint32_t peak;
    for (unsigned i = 1; i <= ECG_SAMPLE_HZ; ++i) {
        if (i == 10) {
            continue;
        }
        const ecg_wave_sample_t sample = {.sequence = i, .code = ecg_simulated_raw(i), .valid = true};
        assert(!ecg_qrs_push(&qrs, sample, &peak));
    }
    assert(qrs.state.learning && qrs.state.warmup > 0);
}

static void test_simulation_and_loss(void)
{
    ecg_pipeline_t pipeline;
    ecg_result_t result;
    ecg_pipeline_init(&pipeline);
    const uint32_t start = UINT32_MAX - 6 * ECG_SAMPLE_HZ;
    const unsigned count = 12 * ECG_SAMPLE_HZ;
    unsigned beats = 0;
    for (unsigned i = 1; i <= count; ++i) {
        const bool ready = ecg_pipeline_push(&pipeline, start + i, ecg_simulated_raw(i),
                                             ECG_SIGNAL_SIMULATION, &result);
        assert(ready == (i > 1));
        if (ready) {
            assert(result.wave.sequence == start + i - 1 && result.wave.valid);
            assert(result.signal == ECG_SIGNAL_SIMULATION);
            beats += result.beat;
        }
    }
    assert(beats >= 11 && beats <= 14);
    assert(result.bpm == ECG_SIM_BPM);
    assert(ecg_pipeline_push(&pipeline, start + count + 1, 0, ECG_SIGNAL_LEADS_OFF, &result));
    assert(result.bpm == ECG_SIM_BPM);
    assert(ecg_pipeline_push(&pipeline, start + count + 2, 0, ECG_SIGNAL_LIVE, &result));
    assert(!result.bpm && !result.beat && !result.wave.valid);
    assert(ecg_pipeline_push(&pipeline, start + count + 3, 0, ECG_SIGNAL_LIVE, &result));
    assert(!result.bpm && !result.beat && result.wave.valid);
}

static void test_contact_steps(int polarity)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    unsigned hits = 0;
    unsigned extra = 0;
    // 72 BPM template: one R peak every 300 samples at offset 96.
    // Apply a 400 ms contact step every 1.7 s, drifting through the template.
    for (unsigned i = 0; i < 30 * ECG_SAMPLE_HZ; ++i) {
        const int step = i > 10 * ECG_SAMPLE_HZ && i % 612 < 144 ? 7000 : 0;
        const int16_t raw = (int16_t)(polarity * ecg_simulated_raw(i + 1) + step);
        ecg_result_t result;
        if (!ecg_pipeline_push(&pipeline, i + 1, raw, ECG_SIGNAL_LIVE, &result) ||
            !result.beat || result.peak_sequence <= 10 * ECG_SAMPLE_HZ) {
            continue;
        }
        const int offset = (int)((result.peak_sequence - 1) % 300) - 96;
        if (offset >= -29 && offset <= 29) {
            ++hits;
        } else {
            ++extra;
        }
    }
    assert(hits >= 21 && extra <= 2);
}

static void test_noise_recovery(void)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    ecg_result_t result;
    unsigned suppressed = 0;
    const uint32_t start = UINT32_MAX - 10 * ECG_SAMPLE_HZ - 120;
    for (unsigned i = 0; i < 17 * ECG_SAMPLE_HZ; ++i) {
        const unsigned elapsed = i - 10 * ECG_SAMPLE_HZ;
        const float burst = elapsed < 100 ? 7000.0f * sinf(6.283185307f * 28 * elapsed / ECG_SAMPLE_HZ) : 0;
        const int16_t raw = (int16_t)(ecg_simulated_raw(i + 1) + burst);
        if (!ecg_pipeline_push(&pipeline, start + i, raw, ECG_SIGNAL_LIVE, &result)) {
            continue;
        }
        if (elapsed == 0) {
            assert(result.bpm == ECG_SIM_BPM);
        }
        if (result.signal == ECG_SIGNAL_NOISY) {
            assert(result.wave.valid && !result.beat && !result.bpm);
            ++suppressed;
        }
        if (elapsed == ECG_SAMPLE_HZ) {
            assert(!result.bpm); // No interval may bridge the burst.
        }
    }
    assert(suppressed >= ECG_SAMPLE_HZ / 2);
    assert(result.signal == ECG_SIGNAL_LIVE && result.bpm == ECG_SIM_BPM);
}

static void test_early_weaker_beats(void)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    unsigned early = 0;
    // After ten seconds of regular beats, alternate short and long intervals.
    for (unsigned i = 0; i < 20 * ECG_SAMPLE_HZ; ++i) {
        const unsigned phase = i % 600;
        int16_t raw = ecg_simulated_raw(i + 1);
        if (i >= 10 * ECG_SAMPLE_HZ) {
            raw = phase < 180 ? ecg_simulated_raw(phase + 1) :
                  phase < 480 ? (int16_t)(ecg_simulated_raw(phase - 180 + 1) * 3 / 5) : 0;
        }
        ecg_result_t result;
        if (ecg_pipeline_push(&pipeline, i + 1, raw, ECG_SIGNAL_LIVE, &result) &&
            result.beat && result.peak_sequence > 10 * ECG_SAMPLE_HZ) {
            const unsigned pos = (result.peak_sequence - 1) % 600;
            if (pos >= 250 && pos <= 300) {
                ++early;
            }
        }
    }
    assert(early == 6);
}

int main(void)
{
    assert(filtered_peak(10) > 900);
    assert(filtered_peak(ECG_DISPLAY_NOTCH_HZ) < 20);
    test_alignment();
    test_clip_hold_and_wrap();
    test_spike_and_baseline();
    test_short_gap_during_learning();
    test_simulation_and_loss();
    test_contact_steps(1);
    test_contact_steps(-1);
    test_noise_recovery();
    test_early_weaker_beats();
    return 0;
}
