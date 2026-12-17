#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "ecg_display.h"
#include "ecg_sim.h"
#if ECG_WIFI
#include "ecg_web.h"
#include "esp_wifi.h"
#endif
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define UART_OUTPUT_ENABLED (ECG_UART_OUTPUT || ECG_DIAGNOSTICS)

enum {
    CLOCK_TICKS_PER_US = 10,
    CLOCK_HZ = CLOCK_TICKS_PER_US * 1000000,
    SAMPLE_PERIOD_TICKS = (CLOCK_HZ + ECG_SAMPLE_HZ / 2) / ECG_SAMPLE_HZ,
    SAMPLE_PERIOD_US = (1000000 + ECG_SAMPLE_HZ / 2) / ECG_SAMPLE_HZ,
    ADS1115_REG_CONVERSION = 0x00,
    ADS1115_REG_CONFIG = 0x01,
    ADS1115_OS = 1u << 15,
    ADS1115_SINGLE_SHOT = 1u << 8,
    ADS1115_DISABLE_COMPARATOR = 3u,
    ADS1115_SETTINGS = BOARD_ADS1115_MUX_BITS | BOARD_ADS1115_PGA_BITS |
                       ADS1115_SINGLE_SHOT | BOARD_ADS1115_RATE_BITS |
                       ADS1115_DISABLE_COMPARATOR,
};

typedef struct {
    int16_t raw;
    uint32_t sequence;
    int64_t timestamp_us;
} sample_t;

typedef struct {
    sample_t sample;
    esp_err_t status;
    bool lod_plus;
    bool lod_minus;
} capture_t;

typedef struct {
    uint32_t adc_errors;
    uint32_t timeouts;
    uint32_t missed_ticks;
    uint32_t busy_skips;
    uint32_t ready_recoveries;
    uint32_t max_jitter_us;
    uint32_t max_wake_us;
    uint32_t queue_drops;
    uint32_t lcd_drops;
    uint32_t rate_hundredths;
    sample_t latest;
    bool lod_plus;
    bool lod_minus;
    esp_err_t adc_status;
} diagnostics_t;

static i2c_master_dev_handle_t adc;
static gptimer_handle_t sample_clock;
static QueueHandle_t sample_queue;
static QueueHandle_t diagnostics_queue;

static void ads1115_log_bus(i2c_master_bus_handle_t bus)
{
    const int idle_sda = gpio_get_level(BOARD_I2C_SDA);
    const int idle_scl = gpio_get_level(BOARD_I2C_SCL);

    // ADDR can select one of four addresses. ESP-IDF probes at 100 kHz.
    for (unsigned address = 0x48; address <= 0x4b; ++address) {
        const esp_err_t status = i2c_master_probe(bus, address, 25);
        char line[112];
        const int length = snprintf(line, sizeof(line),
                                    "# adc probe addr=0x%02x status=%s idle_sda=%d idle_scl=%d\r\n",
                                    address, esp_err_to_name(status), idle_sda, idle_scl);
        if (length > 0 && length < (int)sizeof(line)) {
            uart_write_bytes(BOARD_UART, line, length);
        }
    }
}

static void ads1115_init(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BOARD_ADS1115_ADDR,
        .scl_speed_hz = BOARD_I2C_HZ,
    };

    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));
    if (ECG_DIAGNOSTICS) {
        ads1115_log_bus(bus);
    }
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &adc));
}

static esp_err_t ads1115_read_register(uint8_t reg, uint16_t *value)
{
    uint8_t bytes[2];
    esp_err_t err = i2c_master_transmit_receive(adc, &reg, sizeof(reg), bytes,
                                                sizeof(bytes), ECG_I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        *value = ((uint16_t)bytes[0] << 8) | bytes[1];
    }
    return err;
}

static esp_err_t ads1115_start(sample_t *sample)
{
    const uint16_t command = ADS1115_OS | ADS1115_SETTINGS;
    const uint8_t bytes[] = {ADS1115_REG_CONFIG, command >> 8, command & 0xff};
    const esp_err_t err = i2c_master_transmit(adc, bytes, sizeof(bytes), ECG_I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        sample->timestamp_us = esp_timer_get_time();
    }
    return err;
}

static esp_err_t ads1115_read_result(uint16_t config, sample_t *sample)
{
    if ((config & ~ADS1115_OS) != ADS1115_SETTINGS) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint16_t raw;
    const esp_err_t err = ads1115_read_register(ADS1115_REG_CONVERSION, &raw);
    if (err == ESP_OK) {
        sample->raw = (int16_t)raw;
    }
    return err;
}

static bool ads1115_advance(capture_t *pending, capture_t *next, bool have_pending,
                            diagnostics_t *report, int64_t tick_start)
{
    uint16_t config = 0;
    const bool awaiting_result = have_pending && pending->status == ESP_OK;
    esp_err_t ready;
    for (unsigned retry = 0; ; ++retry) {
        ready = ads1115_read_register(ADS1115_REG_CONFIG, &config);
        if (ready != ESP_OK) {
            break;
        }
        if (config & ADS1115_OS) {
            if (retry) {
                ++report->ready_recoveries;
            }
            break;
        }
        const int64_t now = esp_timer_get_time();
        const int64_t age = now - pending->sample.timestamp_us;
        if (!awaiting_result || age >= ECG_CONVERSION_TIMEOUT_US) {
            ready = ESP_ERR_TIMEOUT;
            break;
        }
        // A delayed start leaves less than one conversion time until this
        // tick. Budget from the actual alarm, including task wake latency.
        // Leave time for the result read, next trigger and its conversion.
        if (age >= 1600 || retry >= 10 || now - tick_start >= SAMPLE_PERIOD_US - 1600) {
            ++report->busy_skips;
            return false;
        }
    }
    if (awaiting_result) {
        // Retrieve the old result before starting another conversion.
        pending->status = ready == ESP_OK ? ads1115_read_result(config, &pending->sample) : ready;
    }
    next->status = ready == ESP_OK ? ads1115_start(&next->sample) : ready;
    next->lod_plus = gpio_get_level(BOARD_AD8232_LOD_PLUS);
    next->lod_minus = gpio_get_level(BOARD_AD8232_LOD_MINUS);
    return true;
}

static void sampling_task(void *arg)
{
    uint32_t sequence = 0;
    diagnostics_t report = {0};
    capture_t pending = {0};
    bool have_pending = false;
    uint32_t successes = 0;
    int64_t window_start = esp_timer_get_time();

    while (true) {
        const uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        sequence += ticks;
        report.missed_ticks += ticks - 1;
        capture_t capture = {.sample.sequence = sequence};

        if (ECG_SIMULATE) {
            capture.sample.timestamp_us = esp_timer_get_time();
            capture.sample.raw = ecg_simulated_raw(sequence);
        } else {
            // The counter reloads at each hardware alarm, before ISR dispatch.
            uint64_t phase_ticks;
            const int64_t wake = esp_timer_get_time();
            ESP_ERROR_CHECK(gptimer_get_raw_count(sample_clock, &phase_ticks));
            const uint32_t phase_us = (uint32_t)phase_ticks / CLOCK_TICKS_PER_US;
            if (ECG_DIAGNOSTICS && phase_us > report.max_wake_us) {
                report.max_wake_us = phase_us;
            }
            if (!ads1115_advance(&pending, &capture, have_pending, &report, wake - phase_us)) {
                ++report.missed_ticks;
                continue;
            }
            const capture_t completed = pending;
            pending = capture;
            if (!have_pending) {
                have_pending = true;
                continue;
            }
            capture = completed;
        }

        const sample_t sample = capture.sample;
        report.adc_status = capture.status;
        report.lod_plus = capture.lod_plus;
        report.lod_minus = capture.lod_minus;
        if (report.adc_status == ESP_OK) {
            if (ECG_DIAGNOSTICS && report.latest.timestamp_us && sample.sequence - report.latest.sequence == 1) {
                // Compare consecutive trigger timestamps, excluding known gaps.
                const int64_t interval = sample.timestamp_us - report.latest.timestamp_us;
                const int64_t error = interval - SAMPLE_PERIOD_US;
                const uint32_t jitter = (uint32_t)(error < 0 ? -error : error);
                if (jitter > report.max_jitter_us) {
                    report.max_jitter_us = jitter;
                }
            }
            report.latest = sample;
            successes++;
            if (UART_OUTPUT_ENABLED && xQueueSend(sample_queue, &sample, 0) != pdPASS) {
                report.queue_drops++;
            }
        } else {
            report.adc_errors++;
            report.timeouts += report.adc_status == ESP_ERR_TIMEOUT;
        }

        ecg_signal_t signal = ECG_SIMULATE ? ECG_SIGNAL_SIMULATION : ECG_SIGNAL_LIVE;
        if (report.adc_status != ESP_OK) {
            signal = ECG_SIGNAL_ADC_ERROR;
        } else if (report.lod_plus || report.lod_minus) {
            signal = ECG_SIGNAL_LEADS_OFF;
        }
        if (!ecg_display_post(sample.sequence, sample.raw, signal)) {
            report.lcd_drops++;
        }

        const int64_t now = esp_timer_get_time();
        const int64_t elapsed = now - window_start;
        if (elapsed >= ECG_DIAG_INTERVAL_US) {
            if (ECG_DIAGNOSTICS || ECG_WIFI) {
                report.rate_hundredths = ((int64_t)successes * 100000000 + elapsed / 2) / elapsed;
            }
            if (ECG_DIAGNOSTICS) {
                xQueueOverwrite(diagnostics_queue, &report);
                report.max_jitter_us = 0;
                report.max_wake_us = 0;
            }
#if ECG_WIFI
            const ecg_web_stats_t stats = {
                .rate_hundredths = report.rate_hundredths,
                .missed_ticks = report.missed_ticks,
                .adc_errors = report.adc_errors,
                .display_drops = report.lcd_drops,
            };
            ecg_web_update_stats(&stats);
#endif
            successes = 0;
            window_start = now;
        }
    }
}

static void uart_task(void *arg)
{
    uint32_t previous = 0;
    bool have_previous = false;
    for (;;) {
        sample_t sample;
        if (xQueueReceive(sample_queue, &sample, pdMS_TO_TICKS(20)) == pdPASS) {
            if (ECG_DIAGNOSTICS && have_previous && sample.sequence - previous != 1) {
                char marker[80];
                const int size = snprintf(marker, sizeof(marker),
                    "# gap prev=%" PRIu32 " next=%" PRIu32 " missing=%" PRIu32 "\r\n",
                    previous, sample.sequence, sample.sequence - previous - 1);
                if (size > 0 && size < (int)sizeof(marker)) {
                    uart_write_bytes(BOARD_UART, marker, size);
                }
            }
            previous = sample.sequence;
            have_previous = true;
            char line[12];
            const int length = snprintf(line, sizeof(line), "%d\r\n", (int)sample.raw);
            uart_write_bytes(BOARD_UART, line, length);
        }

        diagnostics_t report;
        if (ECG_DIAGNOSTICS && xQueueReceive(diagnostics_queue, &report, 0) == pdPASS) {
            char line[352];
            const int length = snprintf(
                line, sizeof(line),
                "# hz=%" PRIu32 ".%02" PRIu32 " seq=%" PRIu32 " t_us=%" PRId64
                " adc=%s errors=%" PRIu32 " timeouts=%" PRIu32 " missed=%" PRIu32
                " busy_skips=%" PRIu32 " ready_recoveries=%" PRIu32 " max_jitter_us=%" PRIu32
                " max_wake_us=%" PRIu32
                " drops=%" PRIu32 " lcd_drops=%" PRIu32 " lod_plus=%d lod_minus=%d\r\n",
                report.rate_hundredths / 100, report.rate_hundredths % 100,
                report.latest.sequence, report.latest.timestamp_us,
                esp_err_to_name(report.adc_status), report.adc_errors, report.timeouts,
                report.missed_ticks, report.busy_skips, report.ready_recoveries, report.max_jitter_us,
                report.max_wake_us, report.queue_drops, report.lcd_drops, report.lod_plus, report.lod_minus);
            if (length > 0 && length < (int)sizeof(line)) {
                uart_write_bytes(BOARD_UART, line, length);
            }
        }
    }
}

static bool IRAM_ATTR sampling_tick(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event,
                                    void *task)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)task, &wake);
    return wake == pdTRUE;
}

static void start_sample_clock(TaskHandle_t sampler)
{
    // Hardware reload keeps the cadence independent of other esp_timer callbacks.
    // Only notify here, all I2C and queue work stays in sampling_task.
    const gptimer_config_t config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = CLOCK_HZ,
    };
    const gptimer_event_callbacks_t callbacks = {.on_alarm = sampling_tick};
    const gptimer_alarm_config_t alarm = {
        .alarm_count = SAMPLE_PERIOD_TICKS,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&config, &sample_clock));
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(sample_clock, &callbacks, sampler));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(sample_clock, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(sample_clock));
    ESP_ERROR_CHECK(gptimer_start(sample_clock));
}

static void board_init(void)
{
    ESP_ERROR_CHECK(gpio_set_level(BOARD_BUZZER, !BOARD_BUZZER_ACTIVE_LEVEL));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_BUZZER, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_AD8232_SDN, !ECG_SIMULATE));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_AD8232_SDN, GPIO_MODE_OUTPUT));
    const gpio_config_t inputs = {
        .pin_bit_mask = (1ULL << BOARD_AD8232_LOD_PLUS) | (1ULL << BOARD_AD8232_LOD_MINUS),
        .mode = GPIO_MODE_INPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs));
}

static void uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = BOARD_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(BOARD_UART, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(BOARD_UART, BOARD_UART_TX, BOARD_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(BOARD_UART, 256, 0, 0, NULL, 0));
}

static esp_err_t play_startup_beeps(void)
{
    if (ECG_STARTUP_BEEPS == 0) {
        return ESP_OK;
    }

    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = ECG_STARTUP_BEEP_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_channel_config_t output = {
        .gpio_num = BOARD_BUZZER,
        .speed_mode = timer.speed_mode,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = timer.timer_num,
        .duty = 0,
        .flags.output_invert = !BOARD_BUZZER_ACTIVE_LEVEL,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), "buzzer", "PWM timer setup failed");
    ESP_RETURN_ON_ERROR(ledc_channel_config(&output), "buzzer", "PWM output setup failed");
    ESP_RETURN_ON_ERROR(ledc_set_duty(output.speed_mode, output.channel, 1u << (LEDC_TIMER_8_BIT - 1)),
                        "buzzer", "PWM duty setup failed");

    for (int beep = 0; beep < ECG_STARTUP_BEEPS; ++beep) {
        ESP_RETURN_ON_ERROR(ledc_update_duty(output.speed_mode, output.channel), "buzzer", "PWM start failed");
        vTaskDelay(pdMS_TO_TICKS(ECG_STARTUP_BEEP_MS));
        // Idle zero before GPIO inversion keeps the active-low driver off.
        ESP_RETURN_ON_ERROR(ledc_stop(output.speed_mode, output.channel, 0), "buzzer", "PWM stop failed");
        if (beep + 1 < ECG_STARTUP_BEEPS) {
            vTaskDelay(pdMS_TO_TICKS(ECG_STARTUP_BEEP_GAP_MS));
        }
    }
    return ESP_OK;
}

#if ECG_WIFI
static void start_network(void)
{
    const esp_err_t status = ecg_web_start();
    if (ECG_DIAGNOSTICS) {
        char line[96];
        const int length = snprintf(line, sizeof(line), "# boot wifi=%s beacon_tu=%d\r\n",
                                    esp_err_to_name(status), ECG_WIFI_BEACON_TU);
        if (length > 0 && length < (int)sizeof(line)) {
            uart_write_bytes(BOARD_UART, line, length);
        }
    }
}

static void network_init_task(void *arg)
{
    start_network();
    vTaskDelete(NULL);
}
#endif

void app_main(void)
{
    board_init();
    if (UART_OUTPUT_ENABLED) {
        uart_init();
        sample_queue = xQueueCreate(ECG_QUEUE_LENGTH, sizeof(sample_t));
        ESP_ERROR_CHECK(sample_queue ? ESP_OK : ESP_ERR_NO_MEM);
    }
    if (ECG_DIAGNOSTICS) {
        diagnostics_queue = xQueueCreate(1, sizeof(diagnostics_t));
        ESP_ERROR_CHECK(diagnostics_queue ? ESP_OK : ESP_ERR_NO_MEM);
        char line[96];
        const int length = snprintf(line, sizeof(line), "# boot app=%s reset=%d buzzer=%d\r\n",
                                    esp_app_get_description()->version, (int)esp_reset_reason(),
                                    ECG_STARTUP_BUZZER);
        if (length > 0 && length < (int)sizeof(line)) {
            uart_write_bytes(BOARD_UART, line, length);
        }
    }
    if (!ECG_SIMULATE) {
        ads1115_init();
    }
    ecg_display_start();

    TaskHandle_t sampler;
    if (UART_OUTPUT_ENABLED) {
        ESP_ERROR_CHECK(xTaskCreate(uart_task, "ecg_uart", 3072, NULL, 4, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
    }
    // Keep I2C acquisition on the same core as the sampling timer.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(sampling_task, "ecg_sample", 3072, NULL,
                                          ECG_SAMPLE_TASK_PRIORITY, &sampler, ECG_SAMPLE_TASK_CORE) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);

    start_sample_clock(sampler);
    if (ECG_DIAGNOSTICS) {
        static const char ready[] = "# boot acquisition ready\r\n";
        uart_write_bytes(BOARD_UART, ready, sizeof(ready) - 1);
    }
    if (ECG_STARTUP_BUZZER) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(play_startup_beeps());
    }
#if ECG_WIFI
    // Allocate network resources on the Wi-Fi core too. Keep the original
    // synchronous startup as a fallback if the temporary stack cannot fit.
    if (xTaskCreatePinnedToCore(network_init_task, "ecg_wifi_init", 5120, NULL, 2, NULL,
                                WIFI_TASK_CORE_ID) != pdPASS) {
        start_network();
    }
#endif
}
