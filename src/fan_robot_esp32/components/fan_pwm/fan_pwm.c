#include "fan_pwm.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>

#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "fan_pwm";

#define FAN_PWM_TIMER LEDC_TIMER_0
#define FAN_PWM_MODE LEDC_LOW_SPEED_MODE

/*
 * 分辨率取 14 bit：在 400 Hz 帧率下 1us ≈ 6.5 counts，
 * 足够表达 ESC 的 1000~2000us 行程且不超过 LEDC 低速定时器上限。
 */
#define FAN_PWM_RESOLUTION_BITS 14u

static fan_pwm_config_t s_config;
static bool s_ready;

static const ledc_channel_t kChannels[FAN_CHANNEL_COUNT] = {
    LEDC_CHANNEL_0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
};

static esp_err_t write_pulse(int index, uint32_t pulse_us)
{
    const uint32_t duty = fan_pwm_pulse_us_to_duty(pulse_us, s_config.freq_hz,
                                                   FAN_PWM_RESOLUTION_BITS);
    esp_err_t err = ledc_set_duty(FAN_PWM_MODE, kChannels[index], duty);
    if (err != ESP_OK) {
        return err;
    }
    return ledc_update_duty(FAN_PWM_MODE, kChannels[index]);
}

static esp_err_t write_all_pulses(const uint32_t pulse_us[FAN_CHANNEL_COUNT])
{
    esp_err_t first_error = ESP_OK;
    for (int i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        const esp_err_t err = write_pulse(i, pulse_us[i]);
        if (err != ESP_OK && first_error == ESP_OK) {
            first_error = err;
        }
    }
    return first_error;
}

esp_err_t fan_pwm_init(const fan_pwm_config_t *config)
{
    if (config == NULL || config->freq_hz == 0u ||
        config->max_pulse_us <= config->min_pulse_us ||
        (uint64_t)config->max_pulse_us * (uint64_t)config->freq_hz >= 1000000ull) {
        return ESP_ERR_INVALID_ARG;
    }

    s_config = *config;

    const ledc_timer_config_t timer = {
        .speed_mode = FAN_PWM_MODE,
        .duty_resolution = (ledc_timer_bit_t)FAN_PWM_RESOLUTION_BITS,
        .timer_num = FAN_PWM_TIMER,
        .freq_hz = s_config.freq_hz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        const ledc_channel_config_t channel = {
            .gpio_num = s_config.gpio[i],
            .speed_mode = FAN_PWM_MODE,
            .channel = kChannels[i],
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = FAN_PWM_TIMER,
            .duty = 0,
            .hpoint = 0,
        };
        err = ledc_channel_config(&channel);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config[%d] failed: %s", i,
                     esp_err_to_name(err));
            return err;
        }
    }

    s_ready = true;
    ESP_LOGI(TAG, "PWM ready: %" PRIu32 " Hz, %" PRIu32 "-%" PRIu32 " us",
             s_config.freq_hz, s_config.min_pulse_us, s_config.max_pulse_us);
    return fan_pwm_disarm();
}

esp_err_t fan_pwm_set_throttle(const float throttle[FAN_CHANNEL_COUNT])
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (throttle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t pulse_us[FAN_CHANNEL_COUNT];
    for (int i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        if (!isfinite(throttle[i]) || throttle[i] < 0.0f || throttle[i] > 1.0f) {
            return ESP_ERR_INVALID_ARG;
        }
        pulse_us[i] = fan_pwm_throttle_to_pulse_us(
            throttle[i], s_config.min_pulse_us, s_config.max_pulse_us);
    }
    return write_all_pulses(pulse_us);
}

esp_err_t fan_pwm_disarm(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t pulse_us[FAN_CHANNEL_COUNT] = {
        s_config.min_pulse_us, s_config.min_pulse_us, s_config.min_pulse_us};
    return write_all_pulses(pulse_us);
}
