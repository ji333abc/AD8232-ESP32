#include <string.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "ecg_baseline.h"
#include "ecg_buttons.h"
#include "ecg_display.h"
#include "ecg_scale.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "st7789.h"

enum {
    PLOT_X = 8, PLOT_Y = 82, PLOT_WIDTH = BOARD_LCD_WIDTH - 2 * PLOT_X,
    PLOT_HEIGHT = 156, PLOT_BASELINE = PLOT_HEIGHT / 2, SWEEP_GAP = 8, STRIP_WIDTH = 16,
    PLOT_SAMPLES = ECG_SAMPLE_HZ * ECG_DISPLAY_SECONDS,
    SCOPE_HISTORY_SAMPLES = PLOT_SAMPLES,
    DISPLAY_DATA_TIMEOUT_US = 500000,
    GRID_DIVISIONS_PER_SECOND = 5,
    GRID_COLUMNS = ECG_DISPLAY_SECONDS * GRID_DIVISIONS_PER_SECOND,
    GRID_HEIGHT = 20,
    LCD_QUEUE_LENGTH = 256,
    COLOR_GRID = ST7789_RGB(64, 36, 40),
    COLOR_GREEN = ST7789_RGB(0, 255, 64),
    COLOR_RED = ST7789_RGB(255, 64, 56),
    COLOR_TEXT = ST7789_RGB(200, 212, 205),
    COLOR_AMBER = ST7789_RGB(184, 166, 106),
};

typedef struct {
    uint32_t sequence;
    int16_t raw;
    ecg_signal_t signal;
} display_sample_t;

typedef struct {
    // Store codes so an entire sweep can be rescaled without losing its position.
    int32_t high;
    int32_t low;
    int32_t last;
    bool valid;
    bool joins_previous;
    bool dirty;
} plot_column_t;

typedef struct {
    plot_column_t columns[PLOT_WIDTH];
    uint32_t sequence;
    unsigned slot;
    int column;
    bool has_sample;
    bool last_valid;
    bool column_has_gap;
} plot_t;

typedef struct {
    int32_t codes[SCOPE_HISTORY_SAMPLES];
    uint32_t sequence;
    unsigned next;
    unsigned count;
} scope_history_t;

static QueueHandle_t display_queue;
static QueueHandle_t view_queue;
static plot_t plot;
static scope_history_t scope;
static ecg_baseline_t baseline;
static DMA_ATTR uint16_t pixels[STRIP_WIDTH * PLOT_HEIGHT];
#if ECG_WIFI
static portMUX_TYPE scope_lock = portMUX_INITIALIZER_UNLOCKED;
static ecg_signal_t scope_signal = ECG_SIGNAL_STARTING;
static uint16_t scope_bpm;
static uint32_t scope_peaks[ECG_DISPLAY_PEAK_CAPACITY];
static unsigned scope_peaks_next;
static unsigned scope_peaks_count;
#endif

static void clear_column(plot_t *wave, int x)
{
    plot_column_t *column = &wave->columns[x];
    if (column->valid) {
        column->valid = false;
        column->dirty = true;
        if (x + 1 < PLOT_WIDTH && wave->columns[x + 1].joins_previous) {
            wave->columns[x + 1].dirty = true;
        }
    }
}

static void clear_plot(plot_t *wave)
{
    memset(wave, 0, sizeof(*wave));
    for (int x = 0; x < PLOT_WIDTH; ++x) {
        wave->columns[x].dirty = true;
    }
}

static void plot_sample(plot_t *wave, const ecg_wave_sample_t *sample, int sweep_gap)
{
    uint32_t elapsed = wave->has_sample ? sample->sequence - wave->sequence : 0;
    if (elapsed >= PLOT_SAMPLES) {
        clear_plot(wave);
        elapsed = 0;
    }
    const int previous_column = wave->column;
    const unsigned advanced_slot = wave->slot + elapsed;
    const int next_column = advanced_slot * PLOT_WIDTH / PLOT_SAMPLES;
    wave->slot = advanced_slot % PLOT_SAMPLES;
    wave->column = next_column % PLOT_WIDTH;
    if (next_column != previous_column) {
        wave->column_has_gap = false;
    }
    for (int step = previous_column + 1; step <= next_column; ++step) {
        const int x = step % PLOT_WIDTH;
        clear_column(wave, x);
        if (sweep_gap > 0) {
            clear_column(wave, (x + sweep_gap) % PLOT_WIDTH);
        }
    }

    if (!sample->valid || (elapsed > 1 && next_column == previous_column)) {
        // A bad point also breaks a column shared with a neighboring usable point.
        wave->column_has_gap = true;
        clear_column(wave, wave->column);
    }

    const bool valid = sample->valid && !wave->column_has_gap;
    if (valid) {
        plot_column_t *column = &wave->columns[wave->column];
        if (!column->valid) {
            column->high = sample->code;
            column->low = sample->code;
            column->joins_previous = wave->last_valid && elapsed == 1 &&
                                     wave->column == previous_column + 1;
        } else {
            // Preserve narrow extrema when several samples share one display column.
            column->high = sample->code > column->high ? sample->code : column->high;
            column->low = sample->code < column->low ? sample->code : column->low;
        }
        column->valid = true;
        column->last = sample->code;
        column->dirty = true;
    }
    wave->last_valid = valid;
    wave->has_sample = true;
    wave->sequence = sample->sequence;
}

static void scope_push(scope_history_t *history, const ecg_wave_sample_t *sample)
{
    const uint32_t elapsed = history->count ? sample->sequence - history->sequence : 1;
    if (elapsed == 0) {
        return;
    }
    if (elapsed >= SCOPE_HISTORY_SAMPLES) {
        history->count = 0;
    }
    const unsigned missing = history->count ? elapsed - 1 : 0;
    for (unsigned i = 0; i < missing; ++i) {
        history->codes[history->next] = INT32_MIN;
        history->next = (history->next + 1) % SCOPE_HISTORY_SAMPLES;
    }
    history->codes[history->next] = sample->valid ? sample->code : INT32_MIN;
    history->next = (history->next + 1) % SCOPE_HISTORY_SAMPLES;
    history->sequence = sample->sequence;
    const unsigned count = history->count + missing + 1;
    history->count = count < SCOPE_HISTORY_SAMPLES ? count : SCOPE_HISTORY_SAMPLES;
}

static int32_t scope_code_at(const scope_history_t *history, unsigned age)
{
    const unsigned index = history->next + SCOPE_HISTORY_SAMPLES - 1 - age;
    return history->codes[index % SCOPE_HISTORY_SAMPLES];
}

static unsigned select_gain(const scope_history_t *history, unsigned previous)
{
    unsigned valid = 0;
    int32_t peak = 0;
    for (unsigned age = 0; age < history->count; ++age) {
        const int32_t code = scope_code_at(history, age);
        if (code != INT32_MIN) {
            ++valid;
            const int32_t magnitude = code < 0 ? -code : code;
            peak = magnitude > peak ? magnitude : peak;
        }
    }
    return ecg_lcd_gain(previous, valid, peak);
}

static void draw_scroll_frame(plot_t *wave, const scope_history_t *history)
{
    if (history->count == 0 || (wave->has_sample && wave->sequence == history->sequence)) {
        return;
    }
    // Anchor the newest sample at the right edge even during startup or after a gap.
    clear_plot(wave);
    wave->slot = PLOT_SAMPLES - history->count;
    for (unsigned remaining = history->count; remaining > 0; --remaining) {
        const unsigned age = remaining - 1;
        const int32_t code = scope_code_at(history, age);
        const ecg_wave_sample_t sample = {
            .sequence = history->sequence - age,
            .code = code,
            .valid = code != INT32_MIN,
        };
        plot_sample(wave, &sample, 0);
    }
}

static void draw_grid(int start, int width)
{
    const uint16_t color = __builtin_bswap16(COLOR_GRID);
    memset(pixels, 0, width * PLOT_HEIGHT * sizeof(pixels[0]));
    for (int y = PLOT_BASELINE % GRID_HEIGHT; y < PLOT_HEIGHT; y += GRID_HEIGHT) {
        for (int x = 0; x < width; ++x) {
            pixels[y * width + x] = color;
        }
    }
    // Round each absolute time division so the 0.2 s spacing does not accumulate pixel error.
    for (int division = 0; division <= GRID_COLUMNS; ++division) {
        const int x = (division * (PLOT_WIDTH - 1) + GRID_COLUMNS / 2) / GRID_COLUMNS - start;
        if (x >= 0 && x < width) {
            for (int y = 0; y < PLOT_HEIGHT; ++y) {
                pixels[y * width + x] = color;
            }
        }
    }
}

static int clamp_row(int y)
{
    return y < 0 ? 0 : y >= PLOT_HEIGHT ? PLOT_HEIGHT - 1 : y;
}

static void redraw_columns(plot_t *wave)
{
    for (int x = 0; x < PLOT_WIDTH; ++x) {
        wave->columns[x].dirty = true;
    }
}

static void flush_plot(plot_t *wave, bool full_grid, unsigned gain, bool inverted)
{
    // Keep the last painted extent across clear_plot(). Scrolling only needs to
    // transfer rows covering the old and new traces, including their joins.
    static uint8_t painted_top[PLOT_WIDTH], painted_bottom[PLOT_WIDTH];
    for (int start = 0; start < PLOT_WIDTH;) {
        if (!wave->columns[start].dirty) {
            ++start;
            continue;
        }
        int width = 1;
        while (width < STRIP_WIDTH && start + width < PLOT_WIDTH &&
               wave->columns[start + width].dirty) {
            ++width;
        }
        draw_grid(start, width);
        int first = full_grid ? 0 : PLOT_HEIGHT;
        int last = full_grid ? PLOT_HEIGHT - 1 : -1;
        for (int local_x = 0; local_x < width; ++local_x) {
            const int x = start + local_x;
            plot_column_t *column = &wave->columns[x];
            column->dirty = false;
            first = painted_top[x] < first ? painted_top[x] : first;
            last = painted_bottom[x] > last ? painted_bottom[x] : last;
            painted_top[x] = PLOT_HEIGHT;
            painted_bottom[x] = 0;
            if (column->valid) {
                // Keep history, extrema and /wave in their original polarity.
                const int high_y = PLOT_BASELINE - ecg_lcd_offset(inverted ? -column->low : column->high, gain);
                const int low_y = PLOT_BASELINE - ecg_lcd_offset(inverted ? -column->high : column->low, gain);
                int top = clamp_row(high_y);
                int bottom = clamp_row(low_y);
                if (x > 0 && column->joins_previous && wave->columns[x - 1].valid) {
                    const int32_t code = wave->columns[x - 1].last;
                    const int previous = clamp_row(PLOT_BASELINE - ecg_lcd_offset(inverted ? -code : code, gain));
                    top = previous < top ? previous : top;
                    bottom = previous > bottom ? previous : bottom;
                }
                painted_top[x] = top;
                painted_bottom[x] = bottom;
                first = top < first ? top : first;
                last = bottom > last ? bottom : last;
                for (int y = top; y <= bottom; ++y) {
                    pixels[y * width + local_x] = __builtin_bswap16(COLOR_GREEN);
                }
                if (high_y < 0) {
                    pixels[local_x] = __builtin_bswap16(COLOR_AMBER);
                }
                if (low_y >= PLOT_HEIGHT) {
                    pixels[(PLOT_HEIGHT - 1) * width + local_x] = __builtin_bswap16(COLOR_AMBER);
                }
            }
        }
        if (first <= last) {
            st7789_write(PLOT_X + start, PLOT_Y + first, width, last - first + 1, pixels + first * width);
        }
        start += width;
    }
}

static void draw_text(int x, int y, const char *text, int cells, int scale, uint16_t color)
{
    // 5x7 uppercase glyphs from the STM32 display driver.
    static const uint8_t letters[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
        {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
        {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
        {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
        {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
        {0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},
    };
    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
        {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
        {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},
    };
    const int width = cells * 6 * scale;
    const int height = 7 * scale;
    const uint16_t color_be = __builtin_bswap16(color);
    memset(pixels, 0, width * height * sizeof(pixels[0]));
    for (int i = 0; i < cells && text[i]; ++i) {
        const uint8_t *glyph;
        if (text[i] >= 'A' && text[i] <= 'Z') {
            glyph = letters[text[i] - 'A'];
        } else if (text[i] >= '0' && text[i] <= '9') {
            glyph = digits[text[i] - '0'];
        } else {
            continue;
        }
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < 5 * scale; ++col) {
                if (glyph[col / scale] & (1u << (row / scale))) {
                    pixels[row * width + i * 6 * scale + col] = color_be;
                }
            }
        }
    }
    st7789_write(x, y, width, height, pixels);
}

static void draw_heart_rate(uint16_t bpm)
{
    enum { WIDTH = 60, HEIGHT = 33 };
    _Static_assert(WIDTH * HEIGHT <= sizeof(pixels) / sizeof(pixels[0]), "BPM buffer too small");
    static const uint8_t digit_segments[] = {
        0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f,
    };
    static const uint8_t segments[7][4] = {
        {3, 0, 11, 3}, {14, 3, 3, 12}, {14, 18, 3, 12}, {3, 30, 11, 3},
        {0, 18, 3, 12}, {0, 3, 3, 12}, {3, 15, 11, 3},
    };
    uint8_t masks[] = {0, 0x40, 0x40};
    if (bpm) {
        masks[0] = bpm >= 100 ? digit_segments[bpm / 100] : 0;
        masks[1] = bpm >= 10 ? digit_segments[(bpm / 10) % 10] : 0;
        masks[2] = digit_segments[bpm % 10];
    }
    // Compose all three digits before the SPI write to avoid a blank frame.
    memset(pixels, 0, WIDTH * HEIGHT * sizeof(pixels[0]));
    for (int digit = 0; digit < 3; ++digit) {
        for (int seg = 0; seg < 7; ++seg) {
            if (masks[digit] & (1u << seg)) {
                const uint8_t *rect = segments[seg];
                for (int y = rect[1]; y < rect[1] + rect[3]; ++y) {
                    for (int x = rect[0]; x < rect[0] + rect[2]; ++x) {
                        pixels[y * WIDTH + digit * 21 + x] = __builtin_bswap16(COLOR_RED);
                    }
                }
            }
        }
    }
    st7789_write(222, 18, WIDTH, HEIGHT, pixels);
}

static void draw_gain(unsigned gain)
{
    const char *label = gain == 16 ? "X16" : gain == 4 ? " X4" : " X1";
    draw_text(274, 64, label, 3, 2, gain == 1 ? COLOR_TEXT : COLOR_AMBER);
}

static void draw_status(ecg_signal_t signal, bool weak)
{
    static const char *const statuses[] = {
        [ECG_SIGNAL_STARTING] = "STARTING", [ECG_SIGNAL_LIVE] = "LIVE",
        [ECG_SIGNAL_SIMULATION] = "SIMULATION", [ECG_SIGNAL_LEADS_OFF] = "LEADS OFF",
        [ECG_SIGNAL_ADC_ERROR] = "ADC ERROR",
        [ECG_SIGNAL_INPUT_CLIP] = "INPUT CLIP",
        [ECG_SIGNAL_NOISY] = "NOISY",
    };
    uint16_t color = COLOR_AMBER;
    if (signal == ECG_SIGNAL_LIVE && !weak) {
        color = COLOR_GREEN;
    } else if (signal == ECG_SIGNAL_LEADS_OFF || signal == ECG_SIGNAL_ADC_ERROR ||
               signal == ECG_SIGNAL_INPUT_CLIP) {
        color = COLOR_RED;
    }
    draw_text(10, 39, weak ? "LOW SIGNAL" : statuses[signal], 12, 2, color);
}

static bool button_pressed(gpio_num_t pin)
{
    return gpio_get_level(pin) == BOARD_BUTTON_ACTIVE_LEVEL;
}

static void button_task(void *arg)
{
    ecg_buttons_t buttons;
    ecg_buttons_init(&buttons, button_pressed(BOARD_BUTTON_PAUSE), button_pressed(BOARD_BUTTON_MODE));
    TickType_t scan = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&scan, pdMS_TO_TICKS(ECG_BUTTON_SCAN_MS));
        if (ecg_buttons_scan(&buttons, button_pressed(BOARD_BUTTON_PAUSE),
                             button_pressed(BOARD_BUTTON_MODE), esp_timer_get_time())) {
            // Publish the entire view so a slow SPI transfer cannot lose a toggle.
            xQueueOverwrite(view_queue, &buttons.view);
        }
    }
}

static void display_task(void *arg)
{
    st7789_init();
    static const uint16_t bars[] = {
        ST7789_RGB(255, 0, 0), ST7789_RGB(0, 255, 0),
        ST7789_RGB(0, 0, 255), ST7789_RGB(255, 255, 255),
    };
    const int bar_width = BOARD_LCD_WIDTH / (sizeof(bars) / sizeof(bars[0]));
    for (int i = 0; i < sizeof(bars) / sizeof(bars[0]); ++i) {
        st7789_fill(i * bar_width, 0, bar_width, BOARD_LCD_HEIGHT, bars[i]);
    }
    vTaskDelay(pdMS_TO_TICKS(ECG_LCD_SELF_TEST_MS));
    st7789_fill(0, 0, BOARD_LCD_WIDTH, BOARD_LCD_HEIGHT, 0);
    draw_text(10, 14, "ECG MONITOR", 11, 2, COLOR_TEXT);
    draw_text(10, 64, "SWEEP", 6, 2, COLOR_GREEN);
    draw_text(192, 24, "HR", 2, 2, COLOR_RED);
    draw_text(286, 32, "BPM", 3, 1, COLOR_RED);
    draw_heart_rate(0);

    ecg_view_t view = {0};
    unsigned gain = 1;
    bool shown_weak = false;
    ecg_signal_t current = ECG_SIGNAL_STARTING;
    ecg_signal_t shown = current;
    uint16_t bpm = 0;
    uint16_t shown_bpm = 0;
    int64_t last_filtered_us = 0;
    ecg_pipeline_t pipeline;
    if (ECG_DIAGNOSTICS) {
        static const char initializing[] = "# boot LCD ready, initializing display filter\r\n";
        uart_write_bytes(BOARD_UART, initializing, sizeof(initializing) - 1);
    }
    ecg_pipeline_init(&pipeline);
    ecg_baseline_init(&baseline);
    draw_status(current, false);
    draw_gain(gain);
    clear_plot(&plot);
    flush_plot(&plot, true, gain, view.inverted);
    // Let app_main start the sampling timer only once the queue can be drained.
    xTaskNotifyGive((TaskHandle_t)arg);
    if (ECG_DIAGNOSTICS) {
        static const char ready[] = "# boot display ready\r\n";
        uart_write_bytes(BOARD_UART, ready, sizeof(ready) - 1);
    }
    TickType_t frame = xTaskGetTickCount();

    for (;;) {
        const int64_t now_us = esp_timer_get_time();
        display_sample_t sample;
        while (xQueueReceive(display_queue, &sample, 0) == pdPASS) {
            ecg_result_t measured, result;
            if (!ecg_pipeline_push(&pipeline, sample.sequence, sample.raw, sample.signal, &measured)) {
                continue;
            }
            last_filtered_us = now_us;
            if (!ecg_baseline_push(&baseline, &measured, &result)) {
                continue;
            }
            current = result.signal;
            bpm = result.bpm;
#if ECG_WIFI
            portENTER_CRITICAL(&scope_lock);
            scope_signal = current;
            scope_bpm = bpm;
            if (result.beat) {
                scope_peaks[scope_peaks_next] = result.peak_sequence;
                scope_peaks_next = (scope_peaks_next + 1) % ECG_DISPLAY_PEAK_CAPACITY;
                if (scope_peaks_count < ECG_DISPLAY_PEAK_CAPACITY) {
                    ++scope_peaks_count;
                }
            }
#endif
            scope_push(&scope, &result.wave);
#if ECG_WIFI
            portEXIT_CRITICAL(&scope_lock);
#endif
            if (!view.paused && !view.scroll) {
                plot_sample(&plot, &result.wave, SWEEP_GAP);
            }
        }
        if (last_filtered_us && now_us - last_filtered_us > DISPLAY_DATA_TIMEOUT_US) {
            last_filtered_us = 0;
            bpm = 0;
            current = ECG_SIGNAL_STARTING;
            ecg_pipeline_init(&pipeline);
            ecg_baseline_init(&baseline);
            clear_plot(&plot);
#if ECG_WIFI
            portENTER_CRITICAL(&scope_lock);
            scope_signal = current;
            scope_bpm = 0;
            scope_peaks_count = 0;
#endif
            scope.count = 0;
#if ECG_WIFI
            portEXIT_CRITICAL(&scope_lock);
#endif
        }
        // Drain the pipeline even while paused. Apply changes at a frame boundary
        // so a new sweep never replays samples queued during the freeze.
        const ecg_view_t previous = view;
        if (xQueueReceive(view_queue, &view, 0) == pdPASS) {
            draw_text(10, 64, view.scroll ? "SCROLL" : "SWEEP", 6, 2, COLOR_GREEN);
            draw_text(100, 64, view.paused ? "PAUSED" : "", 6, 2, COLOR_AMBER);
            if (view.inverted != previous.inverted) {
                draw_text(212, 64, view.inverted ? "INV" : "", 3, 2, COLOR_AMBER);
                redraw_columns(&plot);
            }
            if (!view.paused && (previous.paused || previous.scroll != view.scroll)) {
                clear_plot(&plot);
            }
        }
        if (!view.paused) {
            const unsigned next_gain = select_gain(&scope, gain);
            if (gain != next_gain) {
                gain = next_gain;
                draw_gain(gain);
                redraw_columns(&plot);
            }
            const bool weak = current == ECG_SIGNAL_LIVE && gain == 16 && !bpm;
            if (current != shown || weak != shown_weak) {
                draw_status(current, weak);
                shown = current;
                shown_weak = weak;
            }
            if (bpm != shown_bpm) {
                draw_heart_rate(bpm);
                shown_bpm = bpm;
            }
            if (view.scroll) {
                draw_scroll_frame(&plot, &scope);
            }
            flush_plot(&plot, false, gain, view.inverted);
        }
        const int period_ms = view.scroll && !view.paused ? ECG_SCROLL_REFRESH_MS : ECG_DISPLAY_REFRESH_MS;
        if (xTaskDelayUntil(&frame, pdMS_TO_TICKS(period_ms)) == pdFALSE) {
            // A full-height trace can take longer to send than one frame.
            frame = xTaskGetTickCount();
        }
    }
}

void ecg_display_start(void)
{
    const gpio_config_t buttons = {
        .pin_bit_mask = (1ULL << BOARD_BUTTON_PAUSE) | (1ULL << BOARD_BUTTON_MODE),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&buttons));
    display_queue = xQueueCreate(LCD_QUEUE_LENGTH, sizeof(display_sample_t));
    view_queue = xQueueCreate(1, sizeof(ecg_view_t));
    ESP_ERROR_CHECK(display_queue && view_queue ? ESP_OK : ESP_ERR_NO_MEM);
    // Keep SPI interrupts and floating-point display processing off the sampler's core on S3.
    const BaseType_t display_core = configNUMBER_OF_CORES > 1 ? 1 : 0;
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(display_task, "ecg_lcd", 4096, xTaskGetCurrentTaskHandle(),
                                          3, NULL, display_core) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(button_task, "ecg_buttons", 2048, NULL,
                                          5, NULL, display_core) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
}

bool ecg_display_post(uint32_t sequence, int16_t raw, ecg_signal_t signal)
{
    const display_sample_t sample = {.sequence = sequence, .raw = raw, .signal = signal};
    return xQueueSend(display_queue, &sample, 0) == pdPASS;
}

#if ECG_WIFI
ecg_display_snapshot_t ecg_display_snapshot(int32_t *data, size_t capacity, const uint32_t *after)
{
    portENTER_CRITICAL(&scope_lock);
    const size_t available = scope.count < capacity ? scope.count : capacity;
    const uint32_t elapsed = after ? scope.sequence - *after : 0;
    const bool incremental = after && available && elapsed <= available;
    const size_t count = incremental ? elapsed : available;
    ecg_display_snapshot_t result = {
        .sequence = scope.sequence,
        .signal = scope_signal,
        .bpm = scope_bpm,
        .samples = (uint16_t)count,
        .incremental = incremental,
    };
    const size_t first = (scope.next + SCOPE_HISTORY_SAMPLES - count) % SCOPE_HISTORY_SAMPLES;
    const size_t contiguous = SCOPE_HISTORY_SAMPLES - first;
    const size_t head = count < contiguous ? count : contiguous;
    memcpy(data, scope.codes + first, head * sizeof(*data));
    memcpy(data + head, scope.codes, (count - head) * sizeof(*data));
    for (unsigned i = 0; i < scope_peaks_count; ++i) {
        const unsigned index = (scope_peaks_next + ECG_DISPLAY_PEAK_CAPACITY - 1 - i) %
                               ECG_DISPLAY_PEAK_CAPACITY;
        const uint32_t age = scope.sequence - scope_peaks[index];
        if (age >= available) {
            break;
        }
        data[count + result.peaks++] = age;
    }
    portEXIT_CRITICAL(&scope_lock);
    return result;
}
#endif
