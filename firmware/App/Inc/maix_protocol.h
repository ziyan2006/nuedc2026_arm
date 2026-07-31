#ifndef MAIX_PROTOCOL_H
#define MAIX_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    MAIX_COMMAND_INVALID = 0,
    MAIX_COMMAND_ARM,
    MAIX_COMMAND_DISARM,
    MAIX_COMMAND_STOP,
    MAIX_COMMAND_STATUS,
    MAIX_COMMAND_TASK
} maix_command_type_t;

typedef enum {
    MAIX_PARSE_OK = 0,
    MAIX_PARSE_FORMAT,
    MAIX_PARSE_CRC
} maix_parse_result_t;

typedef struct {
    maix_command_type_t type;
    uint16_t sequence;
    float source_x_mm;
    float source_y_mm;
    float target_x_mm;
    float target_y_mm;
    float rotation_deg;
} maix_command_t;

uint16_t maix_protocol_crc16(const uint8_t *data, size_t length);
size_t maix_protocol_format(char *output, size_t capacity, const char *payload);
maix_parse_result_t maix_protocol_parse(const char *frame,
                                        maix_command_t *command);

#endif


