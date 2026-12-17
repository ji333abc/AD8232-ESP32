#include "ecg_baseline.h"

#include <math.h>
#include <string.h>

_Static_assert(ECG_BASELINE_WINDOW <= UINT8_MAX, "Median indices must fit in a byte");
_Static_assert(2 * ECG_BASELINE_MEAN_RADIUS <= ECG_BASELINE_MEDIAN_RADIUS,
               "All medians used for smoothing must fit in the history");

void ecg_baseline_init(ecg_baseline_t *filter)
{
    memset(filter, 0, sizeof(*filter));
    for (unsigned i = 0; i < ECG_BASELINE_WINDOW; ++i) {
        filter->order[i] = i;
    }
}

// Only the overwritten slot changes rank. Move its index, keeping the results
// themselves in time order and retaining duplicate ADC codes.
static void update_order(ecg_baseline_t *filter, unsigned slot)
{
    uint8_t *order = filter->order;
    const ecg_baseline_point_t *points = filter->points;
    const int32_t code = points[slot].result.wave.code;
    unsigned i = 0;
    while (order[i] != slot) {
        ++i;
    }
    while (i > 0 && points[order[i - 1]].result.wave.code > code) {
        order[i] = order[i - 1];
        --i;
    }
    while (i + 1 < ECG_BASELINE_WINDOW && points[order[i + 1]].result.wave.code < code) {
        order[i] = order[i + 1];
        ++i;
    }
    order[i] = slot;
}

static int32_t window_median(const ecg_baseline_t *filter, uint32_t segment)
{
    // Truncate both windows at startup and faults. Invalid samples leave gaps
    // in the trace and cannot pull the baseline toward a rail or a stale level.
    uint8_t valid[ECG_BASELINE_WINDOW];
    unsigned n = 0;
    for (unsigned i = 0; i < ECG_BASELINE_WINDOW; ++i) {
        const unsigned slot = filter->order[i];
        const ecg_baseline_point_t *point = &filter->points[slot];
        if (point->result.wave.valid && point->segment == segment) {
            valid[n++] = slot;
        }
    }
    // The center point itself is valid, so n is at least one.
    const int32_t lo = filter->points[valid[(n - 1) / 2]].result.wave.code;
    const int32_t hi = filter->points[valid[n / 2]].result.wave.code;
    return (lo + hi) / 2;
}

static ecg_baseline_point_t *at_age(ecg_baseline_t *filter, unsigned age)
{
    return &filter->points[(filter->next + ECG_BASELINE_WINDOW - 1 - age) % ECG_BASELINE_WINDOW];
}

// Walk in sample time, not array indices. A compensated tick contributes
// only to this scratch window. The exported trace still has a missing slot.
static int trace_side(ecg_baseline_t *filter, int32_t *x, int direction, int limit)
{
    const ecg_wave_sample_t *near = &at_age(filter, ECG_BASELINE_DELAY)->result.wave;
    int radius = 0;
    for (int i = 1; radius < limit; ++i) {
        const int age = ECG_BASELINE_DELAY - direction * i;
        const ecg_wave_sample_t *far = &at_age(filter, age)->result.wave;
        if (!far->valid) {
            break;
        }
        const ecg_wave_sample_t *later = direction > 0 ? far : near;
        const ecg_wave_sample_t *earlier = direction > 0 ? near : far;
        const uint32_t delta = later->sequence - earlier->sequence;
        if (delta == 2 && later->gap_compensated) {
            x[direction * ++radius] = (near->code + far->code) / 2;
            if (radius == limit) {
                break;
            }
        } else if (delta != 1) {
            break;
        }
        x[direction * ++radius] = far->code;
        near = far;
    }
    return radius;
}

// Smooth only the visible trace. All windows are centered on the reported
// sample, in the history already held for baseline estimation at 360 Hz.
static int32_t smooth_trace(ecg_baseline_t *filter, const ecg_baseline_point_t *target)
{
    enum { CONTEXT = 29, RADIUS = 16, HALF_STEP = 2, KEEP = 6, FADE = 6 };
    _Static_assert(CONTEXT + ECG_BASELINE_DELAY < ECG_BASELINE_WINDOW,
                   "Display smoothing needs more history");
    int32_t samples[2 * CONTEXT + 1];
    int32_t *x = &samples[CONTEXT];
    x[0] = target->result.wave.code;
    const int left = trace_side(filter, x, -1, CONTEXT);
    const int radius = trace_side(filter, x, 1, left);
    if (radius < RADIUS) {
        return x[0];
    }

    // Compare each 4-sample change to the mean absolute change nearby.
    // Give steep, localized transitions a short kernel. A continuous ripple
    // has much lower contrast. This decision is independent of beat detection.
    const int end = radius - HALF_STEP;
    int32_t total = 0;
    for (int i = -end; i <= end; ++i) {
        const int32_t delta = x[i + HALF_STEP] - x[i - HALF_STEP];
        total += delta < 0 ? -delta : delta;
    }
    const float mean = fmaxf(BOARD_ADS1115_CODES_PER_MV, (float)total / (2 * end + 1));
    float detail = 0;
    for (int i = 1 - KEEP - FADE; i < KEEP + FADE; ++i) {
        const int distance = i < 0 ? -i : i;
        const float proximity = distance <= KEEP ? 1.0f : (float)(KEEP + FADE - distance) / FADE;
        const float contrast = fabsf((float)(x[i + HALF_STEP] - x[i - HALF_STEP])) / mean;
        const float weight = contrast >= 3.7f ? 1.0f : (contrast - 2.6f) / 1.1f;
        detail = fmaxf(detail, proximity * weight);
    }

    // Both triangular kernels have unity DC gain and nonnegative weights.
    const int width = RADIUS + 1;
    int32_t sum = width * x[0];
    for (int i = 1; i <= RADIUS; ++i) {
        sum += (width - i) * (x[-i] + x[i]);
    }
    const float wide = (float)sum / (width * width);
    const float narrow = (x[-1] + 2 * x[0] + x[1]) * 0.25f;
    return (int32_t)lroundf(wide + detail * (narrow - wide));
}

bool ecg_baseline_push(ecg_baseline_t *filter, const ecg_result_t *input, ecg_result_t *output)
{
    if (input->wave.valid) {
        // Keep a common reference over isolated spikes and brief missed ticks.
        if (!filter->connected || input->wave.sequence - filter->last_valid > ECG_SAMPLE_HZ / 20) {
            ++filter->segment;
        }
        filter->last_valid = input->wave.sequence;
        filter->connected = true;
    } else if (input->signal == ECG_SIGNAL_LEADS_OFF || input->signal == ECG_SIGNAL_ADC_ERROR ||
               input->signal == ECG_SIGNAL_INPUT_CLIP) {
        filter->connected = false;
    }

    ecg_baseline_point_t *newest = &filter->points[filter->next];
    newest->result = *input;
    newest->segment = filter->segment;
    update_order(filter, filter->next);
    filter->next = (filter->next + 1) % ECG_BASELINE_WINDOW;

    ecg_baseline_point_t *center = at_age(filter, ECG_BASELINE_MEDIAN_RADIUS);
    if (center->result.wave.valid) {
        center->median = window_median(filter, center->segment);
    }
    if (filter->count < ECG_BASELINE_DELAY) {
        ++filter->count;
        return false;
    }

    const ecg_baseline_point_t *target = at_age(filter, ECG_BASELINE_DELAY);
    *output = target->result;
    if (output->wave.valid) {
        // Leave the history intact for later medians and slope estimates.
        int32_t sum = 0;
        int32_t n = 0;
        for (unsigned age = ECG_BASELINE_DELAY - ECG_BASELINE_MEAN_RADIUS;
             age <= ECG_BASELINE_DELAY + ECG_BASELINE_MEAN_RADIUS; ++age) {
            const ecg_baseline_point_t *point = at_age(filter, age);
            if (point->result.wave.valid && point->segment == target->segment) {
                sum += point->median;
                ++n;
            }
        }
        output->wave.code = smooth_trace(filter, target) - (sum + (sum >= 0 ? n / 2 : -n / 2)) / n;
    }
    return true;
}
