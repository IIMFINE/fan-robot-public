#include "fan_debug.h"

#include <string.h>

void fan_debug_init(fan_debug_parser_t *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

void fan_debug_push(fan_debug_parser_t *parser, uint8_t byte,
                    fan_debug_line_handler_t handler, void *context)
{
    if (parser == NULL) {
        return;
    }
    if (byte == '\r') {
        return;
    }
    if (byte == '\n') {
        if (parser->dropping) {
            parser->lines_dropped++;
        } else if (parser->length > 0u) {
            parser->line[parser->length] = '\0';
            parser->lines_received++;
            if (handler != NULL) {
                handler(parser->line, parser->length, context);
            }
        }
        parser->length = 0u;
        parser->dropping = false;
        return;
    }
    if (parser->dropping) {
        return;
    }
    if (parser->length >= FAN_DEBUG_MAX_LINE) {
        parser->length = 0u;
        parser->dropping = true;
        return;
    }
    parser->line[parser->length++] = (char)byte;
}
