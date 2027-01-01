/*
 * fan_pwm_map —— 油门到脉宽/占空比的纯函数映射（无 ESP-IDF 依赖，可宿主测试）
 */
#ifndef FAN_PWM_MAP_H
#define FAN_PWM_MAP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 把 [0,1] 油门线性映射到 [min_pulse_us, max_pulse_us]；调用者负责范围校验。 */
uint32_t fan_pwm_throttle_to_pulse_us(float throttle, uint32_t min_pulse_us,
                                      uint32_t max_pulse_us);

/*
 * 脉宽转 LEDC 占空比计数值。
 * duty = pulse_us * freq_hz * 2^resolution_bits / 1e6，四舍五入。
 */
uint32_t fan_pwm_pulse_us_to_duty(uint32_t pulse_us, uint32_t freq_hz,
                                  uint32_t resolution_bits);

#ifdef __cplusplus
}
#endif

#endif /* FAN_PWM_MAP_H */
