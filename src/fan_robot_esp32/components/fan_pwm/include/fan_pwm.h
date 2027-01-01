/*
 * fan_pwm —— 3 路 ESC 油门 PWM 输出（ESP-IDF LEDC）
 *
 * 每路输出标准航模 PWM：50~400 Hz 帧率，脉宽 1000us(零油门) ~ 2000us(满油门)。
 * 上层只提供归一化油门 [0,1]，脉宽映射与占空比量化在本组件内完成。
 */
#ifndef FAN_PWM_H
#define FAN_PWM_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "fan_protocol.h"
#include "fan_pwm_map.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int gpio[FAN_CHANNEL_COUNT]; /* 各通道输出 GPIO */
    uint32_t freq_hz;            /* PWM 帧率，如 400 */
    uint32_t min_pulse_us;       /* 零油门脉宽，通常 1000 */
    uint32_t max_pulse_us;       /* 满油门脉宽，通常 2000 */
} fan_pwm_config_t;

/* 初始化 LEDC 定时器与 3 个通道，并输出零油门 */
esp_err_t fan_pwm_init(const fan_pwm_config_t *config);

/* 写入归一化油门；NaN、Inf 和越界值返回 ESP_ERR_INVALID_ARG。 */
esp_err_t fan_pwm_set_throttle(const float throttle[FAN_CHANNEL_COUNT]);

/* 全部通道回到零油门脉宽（失联保护 / 急停使用） */
esp_err_t fan_pwm_disarm(void);

#ifdef __cplusplus
}
#endif

#endif /* FAN_PWM_H */
