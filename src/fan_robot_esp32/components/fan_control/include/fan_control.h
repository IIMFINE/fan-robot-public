/*
 * fan_control —— embed 内部的风扇输出门控和诊断状态。
 *
 * 这是一个无 ESP-IDF 依赖的纯 C 状态模块。它不是进程；它由
 * fan_robot_esp32 的控制任务调用，并把 UART/协议/PWM 的状态集中起来。
 */
#ifndef FAN_CONTROL_H
#define FAN_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fan_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FAN_CONTROL_STOP_REASON_LEN 32u

typedef enum {
    FAN_CONTROL_WAITING = 0,
    FAN_CONTROL_ACTIVE,
    FAN_CONTROL_TIMED_OUT,
    FAN_CONTROL_DEBUG_STOP,
    FAN_CONTROL_FAULT,
} fan_control_state_t;

typedef enum {
    FAN_CONTROL_REJECT_LENGTH = 0,
    FAN_CONTROL_REJECT_MSG_ID,
    FAN_CONTROL_REJECT_CRC,
    FAN_CONTROL_REJECT_RANGE,
} fan_control_reject_reason_t;

typedef struct {
    fan_control_state_t state;
    bool debug_stop;
    bool fault_latched;
    bool output_valid;
    bool zero_output_confirmed;
    uint64_t debug_stop_us;
    float last_rx_throttle[FAN_CHANNEL_COUNT];
    float applied_throttle[FAN_CHANNEL_COUNT];
    uint32_t applied_pulse_us[FAN_CHANNEL_COUNT];
    uint64_t last_uart_byte_us;
    uint64_t last_valid_rx_us;
    uint64_t last_command_us;
    uint64_t last_applied_us;
    uint64_t last_output_us;
    uint32_t valid_frames;
    uint32_t applied_frames;
    uint32_t rejected_frames;
    uint32_t reject_length;
    uint32_t reject_msg_id;
    uint32_t reject_crc;
    uint32_t reject_range;
    uint32_t frame_timeouts;
    uint32_t rx_overflows;
    uint32_t command_timeouts;
    uint32_t pwm_errors;
    uint32_t disarm_attempts;
    uint32_t disarm_failures;
    char stop_reason[FAN_CONTROL_STOP_REASON_LEN];
    char last_pwm_error[FAN_CONTROL_STOP_REASON_LEN];
} fan_control_t;

void fan_control_init(fan_control_t *control, uint64_t now_us);
void fan_control_note_uart_byte(fan_control_t *control, uint64_t now_us);
void fan_control_note_rejection(fan_control_t *control,
                                fan_control_reject_reason_t reason);
void fan_control_note_frame_timeout(fan_control_t *control);
void fan_control_note_rx_overflow(fan_control_t *control);

/* Records a complete, valid frame. Returns whether it may update PWM output. */
bool fan_control_accept_frame(fan_control_t *control, const fan_cmd_t *command,
                              uint64_t now_us);
void fan_control_mark_applied(fan_control_t *control, const fan_cmd_t *command,
                              const uint32_t pulse_us[FAN_CHANNEL_COUNT],
                              uint64_t now_us);

/* Records the result of writing an all-zero output. */
void fan_control_mark_disarm(fan_control_t *control, bool success,
                             const uint32_t pulse_us[FAN_CHANNEL_COUNT],
                             uint64_t now_us);
void fan_control_note_pwm_error(fan_control_t *control, uint64_t now_us,
                                const char *reason);

/* Returns true once for each command timeout that needs a disarm write. */
bool fan_control_check_timeout(fan_control_t *control, uint64_t now_us,
                               uint64_t timeout_us);

/* Debug stop is latched until an explicit, quiet resume. */
bool fan_control_request_debug_stop(fan_control_t *control, uint64_t now_us);
bool fan_control_try_resume(fan_control_t *control, uint64_t now_us,
                            uint64_t quiet_us);
bool fan_control_output_allowed(const fan_control_t *control);

const char *fan_control_state_name(fan_control_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* FAN_CONTROL_H */
