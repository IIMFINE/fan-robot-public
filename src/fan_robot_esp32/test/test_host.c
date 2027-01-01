/*
 * 宿主侧单元测试：协议解析 + 油门映射。
 * 不依赖 ESP-IDF，用 `make -C test` 或 test/run_tests.sh 运行。
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fan_control.h"
#include "fan_debug.h"
#include "fan_protocol.h"
#include "fan_pwm_map.h"

static int g_checks;

#define CHECK(cond)                                                            \
    do {                                                                       \
        g_checks++;                                                            \
        if (!(cond)) {                                                         \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            return 1;                                                          \
        }                                                                      \
    } while (0)

/* 把整帧喂进解析器，返回最后一个字节产生的状态 */
static fan_proto_status_t feed(fan_proto_parser_t *parser, const uint8_t *buf,
                               size_t len, fan_cmd_t *out)
{
    fan_proto_status_t status = FAN_PROTO_NEED_MORE;
    for (size_t i = 0; i < len; ++i) {
        status = fan_proto_push(parser, buf[i], out);
    }
    return status;
}

static int test_roundtrip(void)
{
    fan_cmd_t sent = {.throttle = {0.0f, 0.5f, 1.0f}};
    uint8_t buf[FAN_PROTO_THROTTLE_FRAME_LEN];
    CHECK(fan_proto_encode_throttle(&sent, buf, sizeof(buf)) ==
          FAN_PROTO_THROTTLE_FRAME_LEN);

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    fan_cmd_t got;
    CHECK(feed(&parser, buf, sizeof(buf), &got) == FAN_PROTO_FRAME_OK);
    CHECK(got.throttle[0] == 0.0f);
    CHECK(got.throttle[1] == 0.5f);
    CHECK(got.throttle[2] == 1.0f);
    CHECK(parser.frames_ok == 1 && parser.errors == 0);
    return 0;
}

static int test_leading_garbage_and_resync(void)
{
    fan_cmd_t sent = {.throttle = {0.25f, 0.25f, 0.25f}};
    uint8_t frame[FAN_PROTO_THROTTLE_FRAME_LEN];
    fan_proto_encode_throttle(&sent, frame, sizeof(frame));

    uint8_t stream[8 + sizeof(frame)];
    /* 噪声中包含 0xA5 0xA5，验证 SOF 容错 */
    const uint8_t noise[8] = {0x00, 0xFF, 0xA5, 0xA5, 0x01, 0x5A, 0x7E, 0xA5};
    memcpy(stream, noise, sizeof(noise));
    memcpy(stream + sizeof(noise), frame, sizeof(frame));

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    fan_cmd_t got;
    CHECK(feed(&parser, stream, sizeof(stream), &got) == FAN_PROTO_FRAME_OK);
    CHECK(fabsf(got.throttle[1] - 0.25f) < 1e-6f);
    return 0;
}

static int test_bad_crc(void)
{
    fan_cmd_t sent = {.throttle = {0.1f, 0.2f, 0.3f}};
    uint8_t buf[FAN_PROTO_THROTTLE_FRAME_LEN];
    fan_proto_encode_throttle(&sent, buf, sizeof(buf));
    buf[sizeof(buf) - 1] ^= 0xFFu;

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    CHECK(feed(&parser, buf, sizeof(buf), NULL) == FAN_PROTO_ERR_CRC);
    CHECK(parser.errors == 1);

    /* 错误后仍能解析下一帧 */
    fan_proto_encode_throttle(&sent, buf, sizeof(buf));
    fan_cmd_t got;
    CHECK(feed(&parser, buf, sizeof(buf), &got) == FAN_PROTO_FRAME_OK);
    return 0;
}

static int test_parser_reset_preserves_stats(void)
{
    fan_cmd_t sent = {.throttle = {0.1f, 0.2f, 0.3f}};
    uint8_t frame[FAN_PROTO_THROTTLE_FRAME_LEN];
    fan_proto_encode_throttle(&sent, frame, sizeof(frame));
    frame[sizeof(frame) - 1] ^= 0xFFu;

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    CHECK(feed(&parser, frame, sizeof(frame), NULL) == FAN_PROTO_ERR_CRC);
    CHECK(parser.errors == 1 && parser.crc_errors == 1);
    fan_proto_parser_reset(&parser);
    CHECK(parser.state == FAN_PROTO_STATE_SOF0);
    CHECK(parser.errors == 1 && parser.crc_errors == 1);
    fan_proto_parser_reset_stats(&parser);
    CHECK(parser.errors == 0 && parser.crc_errors == 0);
    return 0;
}

static int test_out_of_range(void)
{
    /* 手工构造 throttle=1.5 的帧，编码器不做裁剪，解析器必须拒绝 */
    fan_cmd_t sent = {.throttle = {1.5f, 0.0f, 0.0f}};
    uint8_t buf[FAN_PROTO_THROTTLE_FRAME_LEN];
    fan_proto_encode_throttle(&sent, buf, sizeof(buf));

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    CHECK(feed(&parser, buf, sizeof(buf), NULL) == FAN_PROTO_ERR_RANGE);

    /* NaN 同样被拒绝 */
    fan_cmd_t nan_cmd = {.throttle = {NAN, 0.0f, 0.0f}};
    fan_proto_encode_throttle(&nan_cmd, buf, sizeof(buf));
    CHECK(feed(&parser, buf, sizeof(buf), NULL) == FAN_PROTO_ERR_RANGE);
    return 0;
}

static int test_unknown_msg_id(void)
{
    uint8_t buf[FAN_PROTO_THROTTLE_FRAME_LEN];
    fan_cmd_t sent = {.throttle = {0.0f, 0.0f, 0.0f}};
    fan_proto_encode_throttle(&sent, buf, sizeof(buf));
    buf[3] = 0x7Fu; /* 篡改 MSG_ID 并重算 CRC */
    const uint16_t crc = fan_proto_crc16(&buf[2], 1u + FAN_PROTO_THROTTLE_LEN);
    buf[sizeof(buf) - 2] = (uint8_t)(crc & 0xFFu);
    buf[sizeof(buf) - 1] = (uint8_t)(crc >> 8);

    fan_proto_parser_t parser;
    fan_proto_parser_init(&parser);
    CHECK(feed(&parser, buf, sizeof(buf), NULL) == FAN_PROTO_ERR_MSG_ID);
    return 0;
}

static int test_pulse_mapping(void)
{
    CHECK(fan_pwm_throttle_to_pulse_us(0.0f, 1000, 2000) == 1000);
    CHECK(fan_pwm_throttle_to_pulse_us(1.0f, 1000, 2000) == 2000);
    CHECK(fan_pwm_throttle_to_pulse_us(0.5f, 1000, 2000) == 1500);
    /* 越界与 NaN 走失效安全路径 */
    CHECK(fan_pwm_throttle_to_pulse_us(-1.0f, 1000, 2000) == 1000);
    CHECK(fan_pwm_throttle_to_pulse_us(2.0f, 1000, 2000) == 2000);
    CHECK(fan_pwm_throttle_to_pulse_us(NAN, 1000, 2000) == 1000);
    return 0;
}

static int test_control_reject_counters(void)
{
    fan_control_t control;
    fan_control_init(&control, 0);
    fan_control_note_rejection(&control, FAN_CONTROL_REJECT_LENGTH);
    fan_control_note_rejection(&control, FAN_CONTROL_REJECT_MSG_ID);
    fan_control_note_rejection(&control, FAN_CONTROL_REJECT_CRC);
    fan_control_note_rejection(&control, FAN_CONTROL_REJECT_RANGE);
    CHECK(control.rejected_frames == 4);
    CHECK(control.reject_length == 1 && control.reject_msg_id == 1);
    CHECK(control.reject_crc == 1 && control.reject_range == 1);
    fan_control_note_frame_timeout(&control);
    fan_control_note_rx_overflow(&control);
    CHECK(control.frame_timeouts == 1 && control.rx_overflows == 1);
    return 0;
}

static int test_duty_mapping(void)
{
    /* 400Hz / 14bit：周期 2500us 对应 16384 counts，1000us -> 6553.6 -> 6554 */
    CHECK(fan_pwm_pulse_us_to_duty(1000, 400, 14) == 6554);
    CHECK(fan_pwm_pulse_us_to_duty(2000, 400, 14) == 13107);
    CHECK(fan_pwm_pulse_us_to_duty(0, 400, 14) == 0);
    /* 脉宽超过周期时被限制在 max_duty-1 */
    CHECK(fan_pwm_pulse_us_to_duty(5000, 400, 14) == 16383);
    return 0;
}

static int test_control_watchdog_and_debug_stop(void)
{
    fan_control_t control;
    fan_control_init(&control, 1000);
    fan_cmd_t command = {.throttle = {0.1f, 0.2f, 0.3f}};
    const uint32_t pulses[FAN_CHANNEL_COUNT] = {1100, 1200, 1300};
    CHECK(fan_control_accept_frame(&control, &command, 2000));
    fan_control_mark_applied(&control, &command, pulses, 2000);
    CHECK(control.state == FAN_CONTROL_ACTIVE);
    CHECK(!fan_control_check_timeout(&control, 101999, 100000));
    CHECK(fan_control_check_timeout(&control, 102001, 100000));
    CHECK(control.state == FAN_CONTROL_TIMED_OUT);

    fan_control_mark_disarm(&control, true, NULL, 102001);
    CHECK(control.zero_output_confirmed && control.output_valid);
    CHECK(fan_control_request_debug_stop(&control, 103000));
    CHECK(control.state == FAN_CONTROL_DEBUG_STOP);
    CHECK(!fan_control_accept_frame(&control, &command, 103000));
    fan_control_note_uart_byte(&control, 202000);
    CHECK(!fan_control_try_resume(&control, 202999, 100000));
    CHECK(fan_control_try_resume(&control, 302001, 100000));
    CHECK(control.state == FAN_CONTROL_WAITING);
    return 0;
}

static const char *g_debug_line;
static size_t g_debug_length;
static void capture_debug_line(const char *line, size_t length, void *context)
{
    (void)context;
    g_debug_line = line;
    g_debug_length = length;
}

static int test_debug_line_parser(void)
{
    fan_debug_parser_t parser;
    fan_debug_init(&parser);
    const char command[] = "fan status\r\n";
    g_debug_line = NULL;
    g_debug_length = 0;
    for (size_t i = 0; i < sizeof(command) - 1u; ++i)
        fan_debug_push(&parser, (uint8_t)command[i], capture_debug_line, NULL);
    CHECK(g_debug_line != NULL && g_debug_length == 10);
    CHECK(strcmp(g_debug_line, "fan status") == 0);

    const char long_byte = 'x';
    fan_debug_init(&parser);
    for (size_t i = 0; i < FAN_DEBUG_MAX_LINE + 1u; ++i)
        fan_debug_push(&parser, (uint8_t)long_byte, capture_debug_line, NULL);
    fan_debug_push(&parser, '\n', capture_debug_line, NULL);
    CHECK(parser.lines_dropped == 1 && parser.lines_received == 0);
    return 0;
}

int main(void)
{
    struct {
        const char *name;
        int (*fn)(void);
    } tests[] = {
        {"roundtrip", test_roundtrip},
        {"resync", test_leading_garbage_and_resync},
        {"bad_crc", test_bad_crc},
        {"parser_reset_stats", test_parser_reset_preserves_stats},
        {"out_of_range", test_out_of_range},
        {"unknown_msg_id", test_unknown_msg_id},
        {"control_reject_counters", test_control_reject_counters},
        {"pulse_mapping", test_pulse_mapping},
        {"duty_mapping", test_duty_mapping},
        {"control_watchdog_debug_stop", test_control_watchdog_and_debug_stop},
        {"debug_line_parser", test_debug_line_parser},
    };

    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (tests[i].fn() != 0) {
            printf("test %s FAILED\n", tests[i].name);
            return 1;
        }
        printf("ok  %s\n", tests[i].name);
    }
    printf("all tests passed (%d checks)\n", g_checks);
    return 0;
}
