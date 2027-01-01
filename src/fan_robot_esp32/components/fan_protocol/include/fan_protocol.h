/*
 * fan_protocol —— 串口定长二进制帧协议（纯 C，无 ESP-IDF 依赖）
 *
 * 帧格式（小端）：
 *   0    1    2     3        4 .. 15         16   17
 *   A5   5A   LEN   MSG_ID   payload(12B)    CRC_L CRC_H
 *
 *   LEN    = MSG_ID + payload 的字节数（SetThrottle 为 13）
 *   MSG_ID = 0x01 (FAN_MSG_SET_THROTTLE)
 *   payload= float32 throttle[3]，取值 [0.0, 1.0]
 *   CRC    = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)，覆盖 LEN..payload
 *
 * 该协议只描述下行（主机 -> ESP32）油门指令，长度固定，便于 MCU 上零分配解析。
 */
#ifndef FAN_PROTOCOL_H
#define FAN_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FAN_PROTO_SOF0 0xA5u
#define FAN_PROTO_SOF1 0x5Au

#define FAN_CHANNEL_COUNT 3

/* 消息 ID */
#define FAN_MSG_SET_THROTTLE 0x01u

/* SetThrottle 的 payload 长度与 LEN 字段值 */
#define FAN_PROTO_THROTTLE_PAYLOAD_LEN (FAN_CHANNEL_COUNT * 4u)
#define FAN_PROTO_THROTTLE_LEN (1u + FAN_PROTO_THROTTLE_PAYLOAD_LEN)
#define FAN_PROTO_THROTTLE_FRAME_LEN (4u + FAN_PROTO_THROTTLE_PAYLOAD_LEN + 2u)

/* 解析器允许的最大 payload，用于固定大小缓冲 */
#define FAN_PROTO_MAX_PAYLOAD 32u

typedef enum {
    FAN_PROTO_NEED_MORE = 0, /* 帧未完成，继续喂字节 */
    FAN_PROTO_FRAME_OK,      /* 得到一帧合法指令，out 已写入 */
    FAN_PROTO_ERR_LEN,       /* LEN 字段非法 */
    FAN_PROTO_ERR_MSG_ID,    /* 未知消息 ID */
    FAN_PROTO_ERR_CRC,       /* CRC 校验失败 */
    FAN_PROTO_ERR_RANGE,     /* 油门值越界或非有限数 */
} fan_proto_status_t;

typedef struct {
    float throttle[FAN_CHANNEL_COUNT]; /* [0,1] */
} fan_cmd_t;

typedef enum {
    FAN_PROTO_STATE_SOF0 = 0,
    FAN_PROTO_STATE_SOF1,
    FAN_PROTO_STATE_LEN,
    FAN_PROTO_STATE_BODY,
    FAN_PROTO_STATE_CRC0,
    FAN_PROTO_STATE_CRC1,
} fan_proto_state_t;

typedef struct {
    fan_proto_state_t state;
    uint8_t len;                                 /* LEN 字段 */
    uint8_t body[1u + FAN_PROTO_MAX_PAYLOAD];    /* MSG_ID + payload */
    uint8_t body_filled;
    uint16_t crc_rx;
    /* 统计量，便于固件侧上报链路质量。解析器复位不会清零这些计数。 */
    uint32_t frames_ok;
    uint32_t errors;
    uint32_t length_errors;
    uint32_t msg_id_errors;
    uint32_t crc_errors;
    uint32_t range_errors;
} fan_proto_parser_t;

void fan_proto_parser_init(fan_proto_parser_t *parser);

/*
 * 丢弃当前半帧并回到寻找帧头状态，但保留累计统计。
 * 用于帧间隔超时、UART 溢出和控制状态切换。
 */
void fan_proto_parser_reset(fan_proto_parser_t *parser);

/* 清零统计并丢弃当前半帧；正常运行时不调用。 */
void fan_proto_parser_reset_stats(fan_proto_parser_t *parser);

/*
 * 喂入一个字节。返回 FAN_PROTO_FRAME_OK 时 out 被填充；
 * 返回任意错误码时解析器已自动复位到寻找 SOF 的状态。
 * out 可为 NULL（仅做校验时）。
 */
fan_proto_status_t fan_proto_push(fan_proto_parser_t *parser, uint8_t byte,
                                  fan_cmd_t *out);

/* CRC-16/CCITT-FALSE */
uint16_t fan_proto_crc16(const uint8_t *data, size_t len);

/*
 * 编码一帧 SetThrottle 到 buf（长度需 >= FAN_PROTO_THROTTLE_FRAME_LEN）。
 * 返回写入字节数，参数非法时返回 0。主机端与自测使用。
 */
size_t fan_proto_encode_throttle(const fan_cmd_t *cmd, uint8_t *buf,
                                 size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* FAN_PROTOCOL_H */
