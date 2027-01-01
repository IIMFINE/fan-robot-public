#include "fan_protocol.h"

#include <math.h>
#include <string.h>

uint16_t fan_proto_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

void fan_proto_parser_init(fan_proto_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    fan_proto_parser_reset(parser);
}

void fan_proto_parser_reset(fan_proto_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    parser->state = FAN_PROTO_STATE_SOF0;
    parser->len = 0;
    parser->body_filled = 0;
    parser->crc_rx = 0;
}

void fan_proto_parser_reset_stats(fan_proto_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    parser->frames_ok = 0;
    parser->errors = 0;
    parser->length_errors = 0;
    parser->msg_id_errors = 0;
    parser->crc_errors = 0;
    parser->range_errors = 0;
    fan_proto_parser_reset(parser);
}

static float read_le_f32(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                    ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void write_le_f32(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    p[0] = (uint8_t)(bits & 0xFFu);
    p[1] = (uint8_t)((bits >> 8) & 0xFFu);
    p[2] = (uint8_t)((bits >> 16) & 0xFFu);
    p[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

/* 复位到寻找帧头，并累加错误计数 */
static fan_proto_status_t fail(fan_proto_parser_t *parser,
                               fan_proto_status_t status)
{
    fan_proto_parser_reset(parser);
    parser->errors++;
    switch (status) {
    case FAN_PROTO_ERR_LEN:
        parser->length_errors++;
        break;
    case FAN_PROTO_ERR_MSG_ID:
        parser->msg_id_errors++;
        break;
    case FAN_PROTO_ERR_CRC:
        parser->crc_errors++;
        break;
    case FAN_PROTO_ERR_RANGE:
        parser->range_errors++;
        break;
    default:
        break;
    }
    return status;
}

static fan_proto_status_t decode_body(fan_proto_parser_t *parser,
                                      fan_cmd_t *out)
{
    const uint8_t msg_id = parser->body[0];
    if (msg_id != FAN_MSG_SET_THROTTLE) {
        return fail(parser, FAN_PROTO_ERR_MSG_ID);
    }
    if (parser->len != FAN_PROTO_THROTTLE_LEN) {
        return fail(parser, FAN_PROTO_ERR_LEN);
    }

    float throttle[FAN_CHANNEL_COUNT];
    for (int i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        throttle[i] = read_le_f32(&parser->body[1 + i * 4]);
        if (!isfinite(throttle[i]) || throttle[i] < 0.0f || throttle[i] > 1.0f) {
            return fail(parser, FAN_PROTO_ERR_RANGE);
        }
    }

    if (out != NULL) {
        memcpy(out->throttle, throttle, sizeof(throttle));
    }
    fan_proto_parser_reset(parser);
    parser->frames_ok++;
    return FAN_PROTO_FRAME_OK;
}

fan_proto_status_t fan_proto_push(fan_proto_parser_t *parser, uint8_t byte,
                                  fan_cmd_t *out)
{
    if (parser == NULL) {
        return FAN_PROTO_NEED_MORE;
    }

    switch (parser->state) {
    case FAN_PROTO_STATE_SOF0:
        if (byte == FAN_PROTO_SOF0) {
            parser->state = FAN_PROTO_STATE_SOF1;
        }
        return FAN_PROTO_NEED_MORE;

    case FAN_PROTO_STATE_SOF1:
        if (byte == FAN_PROTO_SOF1) {
            parser->state = FAN_PROTO_STATE_LEN;
        } else if (byte == FAN_PROTO_SOF0) {
            /* 停留在等待 SOF1，容忍 0xA5 0xA5 0x5A */
        } else {
            parser->state = FAN_PROTO_STATE_SOF0;
        }
        return FAN_PROTO_NEED_MORE;

    case FAN_PROTO_STATE_LEN:
        if (byte == 0 || byte > (1u + FAN_PROTO_MAX_PAYLOAD)) {
            return fail(parser, FAN_PROTO_ERR_LEN);
        }
        parser->len = byte;
        parser->body_filled = 0;
        parser->state = FAN_PROTO_STATE_BODY;
        return FAN_PROTO_NEED_MORE;

    case FAN_PROTO_STATE_BODY:
        parser->body[parser->body_filled++] = byte;
        if (parser->body_filled >= parser->len) {
            parser->state = FAN_PROTO_STATE_CRC0;
        }
        return FAN_PROTO_NEED_MORE;

    case FAN_PROTO_STATE_CRC0:
        parser->crc_rx = byte;
        parser->state = FAN_PROTO_STATE_CRC1;
        return FAN_PROTO_NEED_MORE;

    case FAN_PROTO_STATE_CRC1: {
        parser->crc_rx |= (uint16_t)byte << 8;
        uint8_t scratch[1u + 1u + FAN_PROTO_MAX_PAYLOAD];
        scratch[0] = parser->len;
        memcpy(&scratch[1], parser->body, parser->len);
        const uint16_t crc = fan_proto_crc16(scratch, 1u + parser->len);
        if (crc != parser->crc_rx) {
            return fail(parser, FAN_PROTO_ERR_CRC);
        }
        return decode_body(parser, out);
    }

    default:
        return fail(parser, FAN_PROTO_ERR_LEN);
    }
}

size_t fan_proto_encode_throttle(const fan_cmd_t *cmd, uint8_t *buf,
                                 size_t buf_len)
{
    if (cmd == NULL || buf == NULL || buf_len < FAN_PROTO_THROTTLE_FRAME_LEN) {
        return 0;
    }

    buf[0] = FAN_PROTO_SOF0;
    buf[1] = FAN_PROTO_SOF1;
    buf[2] = (uint8_t)FAN_PROTO_THROTTLE_LEN;
    buf[3] = (uint8_t)FAN_MSG_SET_THROTTLE;
    for (int i = 0; i < FAN_CHANNEL_COUNT; ++i) {
        write_le_f32(&buf[4 + i * 4], cmd->throttle[i]);
    }
    const uint16_t crc =
        fan_proto_crc16(&buf[2], 1u + FAN_PROTO_THROTTLE_LEN);
    buf[4 + FAN_PROTO_THROTTLE_PAYLOAD_LEN] = (uint8_t)(crc & 0xFFu);
    buf[5 + FAN_PROTO_THROTTLE_PAYLOAD_LEN] = (uint8_t)(crc >> 8);
    return FAN_PROTO_THROTTLE_FRAME_LEN;
}
