#include "fan_control.h"

#include <string.h>

static void set_reason(fan_control_t *control, const char *reason)
{
    if (control == NULL) {
        return;
    }
    if (reason == NULL) {
        reason = "none";
    }
    strncpy(control->stop_reason, reason, FAN_CONTROL_STOP_REASON_LEN - 1u);
    control->stop_reason[FAN_CONTROL_STOP_REASON_LEN - 1u] = '\0';
}

void fan_control_init(fan_control_t *control, uint64_t now_us)
{
    if (control == NULL) {
        return;
    }
    memset(control, 0, sizeof(*control));
    control->state = FAN_CONTROL_WAITING;
    control->last_uart_byte_us = now_us;
    control->last_valid_rx_us = 0;
    control->last_command_us = 0;
    control->last_applied_us = 0;
    control->last_output_us = now_us;
    control->debug_stop_us = 0;
    set_reason(control, "startup");
    strcpy(control->last_pwm_error, "none");
}

void fan_control_note_uart_byte(fan_control_t *control, uint64_t now_us)
{
    if (control != NULL) {
        control->last_uart_byte_us = now_us;
    }
}

void fan_control_note_rejection(fan_control_t *control,
                                fan_control_reject_reason_t reason)
{
    if (control == NULL) {
        return;
    }
    control->rejected_frames++;
    switch (reason) {
    case FAN_CONTROL_REJECT_LENGTH:
        control->reject_length++;
        break;
    case FAN_CONTROL_REJECT_MSG_ID:
        control->reject_msg_id++;
        break;
    case FAN_CONTROL_REJECT_CRC:
        control->reject_crc++;
        break;
    case FAN_CONTROL_REJECT_RANGE:
        control->reject_range++;
        break;
    default:
        break;
    }
}

void fan_control_note_frame_timeout(fan_control_t *control)
{
    if (control != NULL) {
        control->frame_timeouts++;
    }
}

void fan_control_note_rx_overflow(fan_control_t *control)
{
    if (control == NULL) {
        return;
    }
    control->rx_overflows++;
    if (!control->debug_stop && !control->fault_latched) {
        control->state = FAN_CONTROL_TIMED_OUT;
        control->output_valid = false;
        set_reason(control, "uart_overflow");
    }
}

bool fan_control_accept_frame(fan_control_t *control, const fan_cmd_t *command,
                              uint64_t now_us)
{
    if (control == NULL || command == NULL) {
        return false;
    }
    memcpy(control->last_rx_throttle, command->throttle,
           sizeof(control->last_rx_throttle));
    control->last_valid_rx_us = now_us;
    control->valid_frames++;
    return fan_control_output_allowed(control);
}

void fan_control_mark_applied(fan_control_t *control, const fan_cmd_t *command,
                              const uint32_t pulse_us[FAN_CHANNEL_COUNT],
                              uint64_t now_us)
{
    if (control == NULL || command == NULL || pulse_us == NULL) {
        return;
    }
    memcpy(control->applied_throttle, command->throttle,
           sizeof(control->applied_throttle));
    memcpy(control->applied_pulse_us, pulse_us,
           sizeof(control->applied_pulse_us));
    control->last_command_us = now_us;
    control->last_applied_us = now_us;
    control->last_output_us = now_us;
    control->applied_frames++;
    control->output_valid = !control->fault_latched;
    control->zero_output_confirmed = command->throttle[0] == 0.0f &&
                                     command->throttle[1] == 0.0f &&
                                     command->throttle[2] == 0.0f;
    if (!control->debug_stop && !control->fault_latched) {
        control->state = FAN_CONTROL_ACTIVE;
        set_reason(control, "none");
    }
}

void fan_control_mark_disarm(fan_control_t *control, bool success,
                             const uint32_t pulse_us[FAN_CHANNEL_COUNT],
                             uint64_t now_us)
{
    if (control == NULL) {
        return;
    }
    control->disarm_attempts++;
    if (!success) {
        control->disarm_failures++;
        control->output_valid = false;
        fan_control_note_pwm_error(control, now_us, "disarm_failed");
        return;
    }
    memset(control->applied_throttle, 0, sizeof(control->applied_throttle));
    if (pulse_us != NULL) {
        memcpy(control->applied_pulse_us, pulse_us,
               sizeof(control->applied_pulse_us));
    } else {
        memset(control->applied_pulse_us, 0,
               sizeof(control->applied_pulse_us));
    }
    control->last_output_us = now_us;
    control->output_valid = !control->fault_latched;
    control->zero_output_confirmed = true;
}

void fan_control_note_pwm_error(fan_control_t *control, uint64_t now_us,
                                const char *reason)
{
    if (control == NULL) {
        return;
    }
    control->pwm_errors++;
    control->fault_latched = true;
    control->debug_stop = false;
    control->output_valid = false;
    control->state = FAN_CONTROL_FAULT;
    control->last_output_us = now_us;
    strncpy(control->last_pwm_error, reason == NULL ? "pwm_error" : reason,
            FAN_CONTROL_STOP_REASON_LEN - 1u);
    control->last_pwm_error[FAN_CONTROL_STOP_REASON_LEN - 1u] = '\0';
    set_reason(control, reason == NULL ? "pwm_error" : reason);
}

bool fan_control_check_timeout(fan_control_t *control, uint64_t now_us,
                               uint64_t timeout_us)
{
    if (control == NULL || control->fault_latched || control->debug_stop ||
        control->state != FAN_CONTROL_ACTIVE || control->last_command_us == 0 ||
        now_us < control->last_command_us ||
        now_us - control->last_command_us <= timeout_us) {
        return false;
    }
    control->command_timeouts++;
    control->state = FAN_CONTROL_TIMED_OUT;
    control->output_valid = false;
    set_reason(control, "command_timeout");
    return true;
}

bool fan_control_request_debug_stop(fan_control_t *control, uint64_t now_us)
{
    if (control == NULL || control->fault_latched) {
        return false;
    }
    control->debug_stop = true;
    control->debug_stop_us = now_us;
    control->state = FAN_CONTROL_DEBUG_STOP;
    control->output_valid = false;
    set_reason(control, "debug_stop");
    return true;
}

bool fan_control_try_resume(fan_control_t *control, uint64_t now_us,
                            uint64_t quiet_us)
{
    if (control == NULL) {
        return false;
    }
    const uint64_t quiet_since =
        control->last_uart_byte_us > control->debug_stop_us
            ? control->last_uart_byte_us
            : control->debug_stop_us;
    if (!control->debug_stop || control->fault_latched ||
        !control->zero_output_confirmed || now_us < quiet_since ||
        now_us - quiet_since < quiet_us) {
        return false;
    }
    control->debug_stop = false;
    control->debug_stop_us = 0;
    control->state = FAN_CONTROL_WAITING;
    control->output_valid = true;
    set_reason(control, "startup");
    return true;
}

bool fan_control_output_allowed(const fan_control_t *control)
{
    return control != NULL && !control->debug_stop && !control->fault_latched;
}

const char *fan_control_state_name(fan_control_state_t state)
{
    switch (state) {
    case FAN_CONTROL_WAITING:
        return "WAITING";
    case FAN_CONTROL_ACTIVE:
        return "ACTIVE";
    case FAN_CONTROL_TIMED_OUT:
        return "TIMED_OUT";
    case FAN_CONTROL_DEBUG_STOP:
        return "DEBUG_STOP";
    case FAN_CONTROL_FAULT:
        return "FAULT";
    default:
        return "UNKNOWN";
    }
}
