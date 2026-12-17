#include <assert.h>
#include <math.h>

#include "ecg_baseline.h"
#include "ecg_scale.h"
#include "ecg_sim.h"

#ifdef NDEBUG
#error "Run baseline tests with assertions enabled"
#endif

static ecg_baseline_t baseline;

static void test_display_scale(void)
{
    const unsigned ready = 2 * ECG_SAMPLE_HZ;
    assert(ecg_lcd_gain(1, ready - 1, 132) == 1);
    const unsigned gain = ecg_lcd_gain(1, ready, 132);
    assert(gain == 16);
    assert(ecg_lcd_offset(-132, gain) == -26);
    assert(ecg_lcd_offset(112, gain) == 22);
    assert(ecg_lcd_offset(0, gain) == 0);
    // The overlap prevents small variations near a boundary changing the scale every frame.
    assert(ecg_lcd_gain(16, ready, 300) == 16);
    assert(ecg_lcd_gain(4, ready, 300) == 4);
    assert(ecg_lcd_gain(16, ready, 600) == 4);
    assert(ecg_lcd_gain(4, ready, 1100) == 4);
    assert(ecg_lcd_gain(1, ready, 1100) == 1);
    assert(ecg_lcd_gain(16, ready, 5000) == 1);
    assert(ecg_lcd_gain(16, 0, 0) == 1);
}

static void test_drift_and_peaks(int polarity)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    ecg_baseline_init(&baseline);
    unsigned peaks = 0;
    unsigned quiet = 0;
    for (unsigned i = 0; i < 12 * ECG_SAMPLE_HZ; ++i) {
        const float phase = 6.283185307f * 0.3f * i / ECG_SAMPLE_HZ;
        const int16_t raw = 2000 + (int)lroundf(2400 * sinf(phase)) +
                            polarity * ecg_simulated_raw(i + 1);
        ecg_result_t measured, out;
        const bool ready = ecg_pipeline_push(&pipeline, i + 1, raw, ECG_SIGNAL_LIVE, &measured) &&
                           ecg_baseline_push(&baseline, &measured, &out);
        assert(ready == (i > ECG_BASELINE_DELAY));
        if (!ready) {
            continue;
        }
        assert(out.wave.sequence == i - ECG_BASELINE_DELAY && out.wave.valid);
        if (out.wave.sequence < ECG_SAMPLE_HZ) {
            continue;
        }
        // 72 BPM template: 300 samples per cycle. The filtered peak is near 98.
        const unsigned pos = (out.wave.sequence - 1) % 300;
        const int32_t code = polarity * out.wave.code;
        if (pos == 98) {
            assert(code > 4000 && code < 5300);
            ++peaks;
        } else if (pos >= 235 && pos <= 285) {
            assert(code >= -3 * ECG_DISPLAY_CODES_PER_PIXEL && code <= 3 * ECG_DISPLAY_CODES_PER_PIXEL);
            ++quiet;
        }
    }
    assert(peaks >= 12 && quiet >= 600);
}

static void test_trace_smoothing(int polarity)
{
    ecg_baseline_init(&baseline);
    // 30 Hz ripple plus a narrow triangular pulse, with no detector flags.
    // The display must retain the pulse even when no beat was detected.
    unsigned quiet = 0;
    int32_t peak = 0;
    unsigned peak_at = 0;
    for (unsigned i = 0; i < 900; ++i) {
        if (i == 215) {
            continue; // One missing slot must not disable smoothing around it.
        }
        const int distance = i > 432 ? i - 432 : 432 - i;
        const int pulse = distance < 6 ? 800 * (6 - distance) : 0;
        const int ripple = (int)lroundf(300 * sinf(6.283185307f * (i % 12) / 12));
        const ecg_result_t in = {
            .wave = {.sequence = i, .code = 1200 + polarity * (pulse + ripple), .valid = true,
                     .gap_compensated = i == 216},
            .signal = ECG_SIGNAL_LIVE,
        };
        ecg_result_t out;
        if (!ecg_baseline_push(&baseline, &in, &out)) {
            continue;
        }
        assert(out.wave.valid && !out.beat && out.bpm == 0);
        const unsigned n = out.wave.sequence;
        assert(n != 215 && out.wave.gap_compensated == (n == 216));
        const int32_t code = polarity * out.wave.code;
        if (n > 150 && n < 300) {
            assert(code >= -50 && code <= 50);
            ++quiet;
        }
        if (code > peak) {
            peak = code;
            peak_at = n;
        }
    }
    assert(quiet == 148 && peak_at == 432 && peak > 4000 && peak < 4900);
}

static void test_repeated_clip_and_recovery(void)
{
    ecg_pipeline_t pipeline;
    ecg_pipeline_init(&pipeline);
    ecg_baseline_init(&baseline);
    const unsigned first = 6 * ECG_SAMPLE_HZ;
    const unsigned end = 13 * ECG_SAMPLE_HZ;
    unsigned events = 0;
    unsigned warnings = 0;
    unsigned recovered = 0;
    for (unsigned i = 0; i < 22 * ECG_SAMPLE_HZ; ++i) {
        int16_t raw = ecg_simulated_raw(i + 1);
        // Repeated rail hits leave visible samples but interrupt QRS warmup.
        if (i >= first && i < end && (i - first) % (ECG_SAMPLE_HZ / 2) == 0) {
            raw = events++ % 2 ? ECG_DISPLAY_RAIL_LOW_CODE : ECG_DISPLAY_RAIL_HIGH_CODE;
        }
        ecg_result_t measured, out;
        if (!ecg_pipeline_push(&pipeline, i + 1, raw, ECG_SIGNAL_LIVE, &measured) ||
            !ecg_baseline_push(&baseline, &measured, &out)) {
            continue;
        }
        const unsigned index = out.wave.sequence - 1;
        if (index == first - 1) {
            assert(out.bpm == ECG_SIM_BPM);
        } else if (index >= first && index < end) {
            assert(!out.beat && out.bpm == 0);
            if ((index - first) % (ECG_SAMPLE_HZ / 2) == 0) {
                assert(out.signal == ECG_SIGNAL_INPUT_CLIP && !out.wave.valid);
                ++warnings;
            }
        } else if (index >= end + 7 * ECG_SAMPLE_HZ) {
            assert(out.signal == ECG_SIGNAL_LIVE && out.bpm == ECG_SIM_BPM);
            ++recovered;
        }
    }
    assert(events > 0 && warnings == events && recovered >= ECG_SAMPLE_HZ);
}

static ecg_result_t fixture(unsigned i)
{
    // Change DC offset across faults, a missing interval and sequence wrap.
    const uint32_t sequence = UINT32_MAX - 150 + i + (i >= 480 ? ECG_SAMPLE_HZ : 0);
    const ecg_signal_t signal = i == 100 ? ECG_SIGNAL_LEADS_OFF :
                                i == 200 ? ECG_SIGNAL_ADC_ERROR :
                                i == 300 ? ECG_SIGNAL_INPUT_CLIP : ECG_SIGNAL_LIVE;
    const bool valid = signal == ECG_SIGNAL_LIVE && i != 400;
    const int32_t level = i < 100 ? 120 : i < 200 ? 5000 : i < 300 ? -9000 :
                          i < 480 ? 1700 : -2500;
    return (ecg_result_t){
        .wave = {.sequence = sequence, .code = valid ? level : 30000, .valid = valid},
        .signal = signal,
        .bpm = valid ? 72 : 0,
        .beat = i == 185,
        .peak_sequence = i == 185 ? sequence - 18 : 0,
    };
}

static void test_alignment_and_reacquisition(void)
{
    ecg_baseline_init(&baseline);
    for (unsigned i = 0; i < 700; ++i) {
        const ecg_result_t in = fixture(i);
        ecg_result_t out;
        const bool ready = ecg_baseline_push(&baseline, &in, &out);
        assert(ready == (i >= ECG_BASELINE_DELAY));
        if (ready) {
            const ecg_result_t expected = fixture(i - ECG_BASELINE_DELAY);
            assert(out.wave.sequence == expected.wave.sequence && out.wave.valid == expected.wave.valid);
            assert(!out.wave.valid || out.wave.code == 0);
            assert(out.signal == expected.signal && out.bpm == expected.bpm);
            assert(out.beat == expected.beat && out.peak_sequence == expected.peak_sequence);
        }
    }
}

int main(void)
{
    test_display_scale();
    test_trace_smoothing(1);
    test_trace_smoothing(-1);
    test_repeated_clip_and_recovery();
    test_alignment_and_reacquisition();
    test_drift_and_peaks(1);
    test_drift_and_peaks(-1);
    return 0;
}
