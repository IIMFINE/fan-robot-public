/* fan_debug —— embed 内部 UART 控制台的有界文本行解析器。 */
#ifndef FAN_DEBUG_H
#define FAN_DEBUG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FAN_DEBUG_MAX_LINE 128u

typedef struct {
    char line[FAN_DEBUG_MAX_LINE + 1u];
    size_t length;
    bool dropping;
    uint32_t lines_received;
    uint32_t lines_dropped;
} fan_debug_parser_t;

typedef void (*fan_debug_line_handler_t)(const char *line, size_t length,
                                         void *context);

void fan_debug_init(fan_debug_parser_t *parser);
void fan_debug_push(fan_debug_parser_t *parser, uint8_t byte,
                    fan_debug_line_handler_t handler, void *context);

#endif /* FAN_DEBUG_H */
