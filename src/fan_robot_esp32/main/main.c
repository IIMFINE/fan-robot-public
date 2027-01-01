/*
 * fan_robot_esp32 主程序
 *
 * 运行实体只有 embed：UART1 接收 hal 的 SetThrottle 帧，UART0 提供维护
 * 控制台，fan_control 统一门控并驱动三路 ESC PWM。UART0 不会绕过状态
 * 门控直接写 PWM；调试停机由固件锁存，必须显式恢复。
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fan_control.h"
#include "fan_debug.h"
#include "fan_protocol.h"
#include "fan_pwm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "fan_main";

/* ---- 按实际接线修改；UART1 是 hal -> embed，UART0 是维护控制台。 ---- */
#define FAN_UART_PORT UART_NUM_1
#define FAN_UART_TX_GPIO 17
#define FAN_UART_RX_GPIO 16
#define FAN_UART_BAUD 921600
#define FAN_UART_RX_BUF 1024
#define FAN_UART_EVENT_QUEUE 8

#define FAN_DEBUG_UART_PORT UART_NUM_0
#define FAN_DEBUG_UART_TX_GPIO 1
#define FAN_DEBUG_UART_RX_GPIO 3
#define FAN_DEBUG_UART_BAUD 115200
#define FAN_DEBUG_UART_RX_BUF 512
#define FAN_DEBUG_UART_TX_BUF 1024

#define FAN_PWM_GPIO_0 18
#define FAN_PWM_GPIO_1 19
#define FAN_PWM_GPIO_2 21
#define FAN_PWM_FREQ_HZ 400u
#define FAN_PWM_MIN_PULSE_US 1000u
#define FAN_PWM_MAX_PULSE_US 2000u

/* hal 默认 watchdog 为 80ms；embed 保留更宽的独立 100ms 防护。 */
#define FAN_CMD_TIMEOUT_MS 100u
#define FAN_FRAME_TIMEOUT_MS 10u
#define FAN_DEBUG_RESUME_QUIET_MS 100u
#define FAN_UART_CHUNK 128u
#define FAN_DEBUG_CHUNK 64u
#define FAN_CONTROL_LOOP_MS 1u

typedef struct {
    fan_control_t control;
    fan_proto_parser_t protocol;
    fan_debug_parser_t debug_parser;
    QueueHandle_t uart_events;
    uint64_t last_overflow_log_us;
} fan_app_context_t;

static uint64_t now_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

static uint64_t age_us(uint64_t now, uint64_t then)
{
    if (then == 0u || now < then) {
        return 0u;
    }
    return now - then;
}

static void debug_write(const char *format, ...)
{
    char response[768];
    va_list arguments;
    va_start(arguments, format);
    const int length = vsnprintf(response, sizeof(response), format, arguments);
    va_end(arguments);
    if (length <= 0) {
        return;
    }
    const size_t bounded = (size_t)length < sizeof(response)
                               ? (size_t)length
                               : sizeof(response) - 1u;
    size_t available = 0u;
    if (uart_get_tx_buffer_free_size(FAN_DEBUG_UART_PORT, &available) != ESP_OK ||
        available < bounded) {
        return;
    }
    (void)uart_write_bytes(FAN_DEBUG_UART_PORT, response, bounded);
}

static void uart_setup(fan_app_context_t *context)
{
    const uart_config_t control_config = {
        .baud_rate = FAN_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(FAN_UART_PORT, FAN_UART_RX_BUF, 0,
                                        FAN_UART_EVENT_QUEUE,
                                        &context->uart_events, 0));
    ESP_ERROR_CHECK(uart_param_config(FAN_UART_PORT, &control_config));
    ESP_ERROR_CHECK(uart_set_pin(FAN_UART_PORT, FAN_UART_TX_GPIO,
                                 FAN_UART_RX_GPIO, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    const uart_config_t debug_config = {
        .baud_rate = FAN_DEBUG_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (!uart_is_driver_installed(FAN_DEBUG_UART_PORT)) {
        ESP_ERROR_CHECK(uart_driver_install(FAN_DEBUG_UART_PORT,
                                            FAN_DEBUG_UART_RX_BUF,
                                            FAN_DEBUG_UART_TX_BUF, 0, NULL, 0));
    }
    ESP_ERROR_CHECK(uart_param_config(FAN_DEBUG_UART_PORT, &debug_config));
    ESP_ERROR_CHECK(uart_set_pin(FAN_DEBUG_UART_PORT, FAN_DEBUG_UART_TX_GPIO,
                                 FAN_DEBUG_UART_RX_GPIO, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_flush_input(FAN_DEBUG_UART_PORT));
}

static void pwm_setup(void)
{
    const fan_pwm_config_t config = {
        .gpio = {FAN_PWM_GPIO_0, FAN_PWM_GPIO_1, FAN_PWM_GPIO_2},
        .freq_hz = FAN_PWM_FREQ_HZ,
        .min_pulse_us = FAN_PWM_MIN_PULSE_US,
        .max_pulse_us = FAN_PWM_MAX_PULSE_US,
    };
    ESP_ERROR_CHECK(fan_pwm_init(&config));
}

static void parser_reset(fan_app_context_t *context)
{
    fan_proto_parser_reset(&context->protocol);
}

static void mark_disarm(fan_app_context_t *context, uint64_t timestamp_us,
                        const char *reason)
{
    const esp_err_t error = fan_pwm_disarm();
    const uint32_t pulses[FAN_CHANNEL_COUNT] = {
        FAN_PWM_MIN_PULSE_US, FAN_PWM_MIN_PULSE_US, FAN_PWM_MIN_PULSE_US};
    fan_control_mark_disarm(&context->control, error == ESP_OK, pulses,
                            timestamp_us);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "disarm failed (%s): %s", reason,
                 esp_err_to_name(error));
    }
}

static void clear_control_input(fan_app_context_t *context)
{
    (void)uart_flush_input(FAN_UART_PORT);
    parser_reset(context);
}

static void note_protocol_rejection(fan_app_context_t *context,
                                    fan_proto_status_t status)
{
    fan_control_reject_reason_t reason = FAN_CONTROL_REJECT_LENGTH;
    switch (status) {
    case FAN_PROTO_ERR_MSG_ID:
        reason = FAN_CONTROL_REJECT_MSG_ID;
        break;
    case FAN_PROTO_ERR_CRC:
        reason = FAN_CONTROL_REJECT_CRC;
        break;
    case FAN_PROTO_ERR_RANGE:
        reason = FAN_CONTROL_REJECT_RANGE;
        break;
    case FAN_PROTO_ERR_LEN:
    default:
        reason = FAN_CONTROL_REJECT_LENGTH;
        break;
    }
    fan_control_note_rejection(&context->control, reason);
}

static void apply_frame(fan_app_context_t *context, const fan_cmd_t *command,
                        uint64_t timestamp_us)
{
    if (!fan_control_accept_frame(&context->control, command, timestamp_us)) {
        return;
    }
    const esp_err_t error = fan_pwm_set_throttle(command->throttle);
    if (error != ESP_OK) {
        fan_control_note_pwm_error(&context->control, timestamp_us,
                                   "throttle_write_failed");
        mark_disarm(context, timestamp_us, "throttle_write_failed");
        ESP_LOGE(TAG, "throttle write failed: %s", esp_err_to_name(error));
        return;
    }
    uint32_t pulses[FAN_CHANNEL_COUNT];
    for (size_t i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        pulses[i] = fan_pwm_throttle_to_pulse_us(
            command->throttle[i], FAN_PWM_MIN_PULSE_US,
            FAN_PWM_MAX_PULSE_US);
    }
    fan_control_mark_applied(&context->control, command, pulses, timestamp_us);
}

static void handle_uart_event(fan_app_context_t *context,
                              const uart_event_t *event, uint64_t timestamp_us)
{
    if (event->type != UART_FIFO_OVF && event->type != UART_BUFFER_FULL) {
        return;
    }
    if (timestamp_us - context->last_overflow_log_us >= 1000000u) {
        ESP_LOGW(TAG, "UART1 RX overflow; clearing pending control input");
        context->last_overflow_log_us = timestamp_us;
    }
    fan_control_note_rx_overflow(&context->control);
    clear_control_input(context);
    mark_disarm(context, timestamp_us, "uart_overflow");
}

static void process_control_uart(fan_app_context_t *context)
{
    uart_event_t event;
    while (xQueueReceive(context->uart_events, &event, 0) == pdTRUE) {
        handle_uart_event(context, &event, now_us());
    }

    uint8_t bytes[FAN_UART_CHUNK];
    const int count = uart_read_bytes(FAN_UART_PORT, bytes, sizeof(bytes), 0);
    if (count <= 0) {
        return;
    }
    for (int i = 0; i < count; ++i) {
        const uint64_t byte_time_us = now_us();
        fan_control_note_uart_byte(&context->control, byte_time_us);
        fan_cmd_t command;
        const fan_proto_status_t status =
            fan_proto_push(&context->protocol, bytes[i], &command);
        if (status == FAN_PROTO_NEED_MORE) {
            continue;
        }
        if (status != FAN_PROTO_FRAME_OK) {
            note_protocol_rejection(context, status);
            continue;
        }
        apply_frame(context, &command, byte_time_us);
    }
}

static void append_age(char *buffer, size_t capacity, const char *name,
                       uint64_t now, uint64_t timestamp)
{
    const size_t used = strlen(buffer);
    if (used >= capacity) {
        return;
    }
    const uint64_t age = age_us(now, timestamp);
    if (timestamp == 0u) {
        (void)snprintf(buffer + used, capacity - used, "%s=none ", name);
    } else {
        (void)snprintf(buffer + used, capacity - used, "%s=%" PRIu64 " ",
                       name, age / 1000u);
    }
}

static void debug_status(const fan_app_context_t *context)
{
    const fan_control_t *control = &context->control;
    const uint64_t timestamp_us = now_us();
    char line[768] = {0};
    (void)snprintf(line, sizeof(line),
                   "OK state=%s stop_reason=%s output_valid=%d "
                   "zero_output=%d last_pwm_error=%s pwm_errors=%" PRIu32 " ",
                   fan_control_state_name(control->state), control->stop_reason,
                   control->output_valid, control->zero_output_confirmed,
                   control->last_pwm_error, control->pwm_errors);
    append_age(line, sizeof(line), "last_valid_rx_age_ms", timestamp_us,
               control->last_valid_rx_us);
    append_age(line, sizeof(line), "last_applied_age_ms", timestamp_us,
               control->last_applied_us);
    const size_t used = strlen(line);
    (void)snprintf(line + used, sizeof(line) - used,
                   "last_rx=[%.4f,%.4f,%.4f] applied=[%.4f,%.4f,%.4f] "
                   "pulse_us=[%" PRIu32 ",%" PRIu32 ",%" PRIu32 "]\r\n",
                   control->last_rx_throttle[0], control->last_rx_throttle[1],
                   control->last_rx_throttle[2], control->applied_throttle[0],
                   control->applied_throttle[1], control->applied_throttle[2],
                   control->applied_pulse_us[0], control->applied_pulse_us[1],
                   control->applied_pulse_us[2]);
    debug_write("%s", line);
}

static void debug_stats(const fan_app_context_t *context)
{
    const fan_control_t *control = &context->control;
    const fan_proto_parser_t *protocol = &context->protocol;
    debug_write("OK valid=%" PRIu32 " applied=%" PRIu32 " rejected=%" PRIu32
                " length=%" PRIu32 " msg_id=%" PRIu32 " crc=%" PRIu32
                " range=%" PRIu32 " frame_timeout=%" PRIu32
                " overflow=%" PRIu32 " command_timeout=%" PRIu32
                " pwm_error=%" PRIu32 " disarm=%" PRIu32
                " disarm_failed=%" PRIu32 " parser_ok=%" PRIu32
                " parser_error=%" PRIu32 "\r\n",
                control->valid_frames, control->applied_frames,
                control->rejected_frames, control->reject_length,
                control->reject_msg_id, control->reject_crc,
                control->reject_range, control->frame_timeouts,
                control->rx_overflows, control->command_timeouts,
                control->pwm_errors, control->disarm_attempts,
                control->disarm_failures, protocol->frames_ok,
                protocol->errors);
}

static void debug_config(void)
{
    debug_write("OK uart1=%d baud=%d rx=%d tx=%d uart0=%d baud=%d "
                "pwm_gpio=[%d,%d,%d] pwm_hz=%u pulse_us=[%u,%u] "
                "timeout_ms=%u frame_timeout_ms=%u\r\n",
                (int)FAN_UART_PORT, FAN_UART_BAUD, FAN_UART_RX_GPIO,
                FAN_UART_TX_GPIO, (int)FAN_DEBUG_UART_PORT,
                FAN_DEBUG_UART_BAUD, FAN_PWM_GPIO_0, FAN_PWM_GPIO_1,
                FAN_PWM_GPIO_2, FAN_PWM_FREQ_HZ, FAN_PWM_MIN_PULSE_US,
                FAN_PWM_MAX_PULSE_US, FAN_CMD_TIMEOUT_MS,
                FAN_FRAME_TIMEOUT_MS);
}

static void debug_line_handler(const char *line, size_t length, void *context)
{
    fan_app_context_t *app = (fan_app_context_t *)context;
    const uint64_t timestamp_us = now_us();
    (void)length;
    if (strcmp(line, "help") == 0) {
        debug_write("OK commands=help|fan status|fan stats|fan config|fan stop|fan resume\r\n");
        return;
    }
    if (strcmp(line, "fan status") == 0) {
        debug_status(app);
        return;
    }
    if (strcmp(line, "fan stats") == 0) {
        debug_stats(app);
        return;
    }
    if (strcmp(line, "fan config") == 0) {
        debug_config();
        return;
    }
    if (strcmp(line, "fan stop") == 0) {
        if (!fan_control_request_debug_stop(&app->control, timestamp_us)) {
            debug_write("ERR fan_stop fault_latched\r\n");
            return;
        }
        clear_control_input(app);
        mark_disarm(app, timestamp_us, "debug_stop");
        if (app->control.fault_latched) {
            debug_write("ERR fan_stop disarm_failed\r\n");
            return;
        }
        debug_write("OK fan_stop latched\r\n");
        return;
    }
    if (strcmp(line, "fan resume") == 0) {
        if (!fan_control_try_resume(&app->control, timestamp_us,
                                    FAN_DEBUG_RESUME_QUIET_MS * 1000u)) {
            debug_write("ERR fan_resume requires quiet_uart1_zero_output_no_fault\r\n");
            return;
        }
        clear_control_input(app);
        debug_write("OK fan_resume waiting_for_frame\r\n");
        return;
    }
    debug_write("ERR unknown_command\r\n");
}

static void process_debug_uart(fan_app_context_t *context)
{
    uint8_t bytes[FAN_DEBUG_CHUNK];
    const int count = uart_read_bytes(FAN_DEBUG_UART_PORT, bytes,
                                      sizeof(bytes), 0);
    if (count <= 0) {
        return;
    }
    for (int i = 0; i < count; ++i) {
        fan_debug_push(&context->debug_parser, bytes[i], debug_line_handler,
                       context);
    }
}

static void check_partial_frame_timeout(fan_app_context_t *context,
                                        uint64_t timestamp_us)
{
    if (context->protocol.state == FAN_PROTO_STATE_SOF0 ||
        age_us(timestamp_us, context->control.last_uart_byte_us) <=
            FAN_FRAME_TIMEOUT_MS * 1000u) {
        return;
    }
    fan_proto_parser_reset(&context->protocol);
    fan_control_note_frame_timeout(&context->control);
}

static void check_command_timeout(fan_app_context_t *context,
                                  uint64_t timestamp_us)
{
    if (!fan_control_check_timeout(&context->control, timestamp_us,
                                   FAN_CMD_TIMEOUT_MS * 1000u)) {
        return;
    }
    clear_control_input(context);
    mark_disarm(context, timestamp_us, "command_timeout");
    ESP_LOGW(TAG, "command timeout; output disarmed");
}

void app_main(void)
{
    fan_app_context_t context;
    memset(&context, 0, sizeof(context));
    uart_setup(&context);
    pwm_setup();
    fan_proto_parser_init(&context.protocol);
    fan_debug_init(&context.debug_parser);
    fan_control_init(&context.control, now_us());
    mark_disarm(&context, now_us(), "startup");

    ESP_LOGI(TAG, "embed ready: UART1 control, UART0 debug console");
    debug_write("OK fan_robot_esp32 ready; type help\r\n");

    for (;;) {
        /* 先消费 UART1，保证 fan resume 看到最新的控制口活动。 */
        process_control_uart(&context);
        process_debug_uart(&context);
        const uint64_t timestamp_us = now_us();
        check_partial_frame_timeout(&context, timestamp_us);
        check_command_timeout(&context, timestamp_us);
        vTaskDelay(pdMS_TO_TICKS(FAN_CONTROL_LOOP_MS));
    }
}
