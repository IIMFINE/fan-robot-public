#include "fan_pwm_map.h"

#include <math.h>

uint32_t fan_pwm_throttle_to_pulse_us(float throttle, uint32_t min_pulse_us,
                                      uint32_t max_pulse_us)
{
    if (max_pulse_us <= min_pulse_us) {
        return min_pulse_us;
    }
    /* NaN 与负值都按零油门处理，保证失效安全 */
    if (!isfinite(throttle) || throttle <= 0.0f) {
        return min_pulse_us;
    }
    if (throttle >= 1.0f) {
        return max_pulse_us;
    }
    const float span = (float)(max_pulse_us - min_pulse_us);
    return min_pulse_us + (uint32_t)lroundf(throttle * span);
}

uint32_t fan_pwm_pulse_us_to_duty(uint32_t pulse_us, uint32_t freq_hz,
                                  uint32_t resolution_bits)
{
    if (freq_hz == 0u || resolution_bits == 0u || resolution_bits > 20u) {
        return 0u;
    }
    const uint64_t max_duty = 1ull << resolution_bits;
    const uint64_t numerator =
        (uint64_t)pulse_us * (uint64_t)freq_hz * max_duty;
    uint64_t duty = (numerator + 500000ull) / 1000000ull; /* 四舍五入 */
    if (duty > max_duty - 1ull) {
        duty = max_duty - 1ull;
    }
    return (uint32_t)duty;
}
