#include "maix_protocol.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAIX_FRAME_MAX 160u
#define MAIX_TOKEN_MAX 8u

uint16_t maix_protocol_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    size_t index;

    if (data == NULL) {
        return crc;
    }
    for (index = 0u; index < length; ++index) {
        unsigned int bit;
        crc ^= (uint16_t)data[index] << 8u;
        for (bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x8000u) != 0u
                      ? (uint16_t)((crc << 1u) ^ 0x1021u)
                      : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

size_t maix_protocol_format(char *output, size_t capacity, const char *payload)
{
    uint16_t crc;
    int written;

    if (output == NULL || payload == NULL || capacity == 0u) {
        return 0u;
    }
    crc = maix_protocol_crc16((const uint8_t *)payload, strlen(payload));
    written = snprintf(output, capacity, "$%s*%04X\r\n", payload, crc);
    if (written < 0 || (size_t)written >= capacity) {
        output[0] = '\0';
        return 0u;
    }
    return (size_t)written;
}

static bool parse_uint16_token(const char *token, uint16_t *value)
{
    char *end;
    unsigned long parsed;

    errno = 0;
    parsed = strtoul(token, &end, 10);
    if (errno != 0 || end == token || *end != '\0' || parsed > 65535ul) {
        return false;
    }
    *value = (uint16_t)parsed;
    return true;
}

static bool parse_float_token(const char *token, float *value)
{
    char *end;
    float parsed;

    errno = 0;
    parsed = strtof(token, &end);
    if (errno != 0 || end == token || *end != '\0' || !isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

static size_t split_tokens(char *payload, char **tokens)
{
    size_t count = 0u;
    char *cursor = payload;

    while (count < MAIX_TOKEN_MAX) {
        tokens[count++] = cursor;
        cursor = strchr(cursor, ',');
        if (cursor == NULL) {
            break;
        }
        *cursor++ = '\0';
    }
    return count;
}

maix_parse_result_t maix_protocol_parse(const char *frame,
                                        maix_command_t *command)
{
    char buffer[MAIX_FRAME_MAX];
    char *tokens[MAIX_TOKEN_MAX];
    const char *star;
    char *crc_end;
    unsigned long expected_crc;
    uint16_t actual_crc;
    size_t payload_length;
    size_t token_count;

    if (frame == NULL || command == NULL || frame[0] != '$') {
        return MAIX_PARSE_FORMAT;
    }
    star = strchr(frame + 1, '*');
    if (star == NULL || (size_t)(star - frame - 1) >= sizeof(buffer)) {
        return MAIX_PARSE_FORMAT;
    }
    errno = 0;
    expected_crc = strtoul(star + 1, &crc_end, 16);
    if (errno != 0 || crc_end != star + 5 || expected_crc > 0xFFFFul ||
        (*crc_end != '\0' && strcmp(crc_end, "\r\n") != 0 &&
         strcmp(crc_end, "\n") != 0)) {
        return MAIX_PARSE_FORMAT;
    }

    payload_length = (size_t)(star - frame - 1);
    actual_crc = maix_protocol_crc16((const uint8_t *)(frame + 1),
                                     payload_length);
    if ((uint16_t)expected_crc != actual_crc) {
        return MAIX_PARSE_CRC;
    }

    memcpy(buffer, frame + 1, payload_length);
    buffer[payload_length] = '\0';
    memset(command, 0, sizeof(*command));
    token_count = split_tokens(buffer, tokens);

    if (token_count == 2u && strcmp(tokens[0], "ARM") == 0 &&
        parse_uint16_token(tokens[1], &command->sequence)) {
        command->type = MAIX_COMMAND_ARM;
    }
    else if (token_count == 2u && strcmp(tokens[0], "DISARM") == 0 &&
             parse_uint16_token(tokens[1], &command->sequence)) {
        command->type = MAIX_COMMAND_DISARM;
    }
    else if (token_count == 2u && strcmp(tokens[0], "STOP") == 0 &&
             parse_uint16_token(tokens[1], &command->sequence)) {
        command->type = MAIX_COMMAND_STOP;
    }
    else if (token_count == 2u && strcmp(tokens[0], "STATUS") == 0 &&
             parse_uint16_token(tokens[1], &command->sequence)) {
        command->type = MAIX_COMMAND_STATUS;
    }
    else if (token_count == 7u && strcmp(tokens[0], "TASK") == 0 &&
             parse_uint16_token(tokens[1], &command->sequence) &&
             parse_float_token(tokens[2], &command->source_x_mm) &&
             parse_float_token(tokens[3], &command->source_y_mm) &&
             parse_float_token(tokens[4], &command->target_x_mm) &&
             parse_float_token(tokens[5], &command->target_y_mm) &&
             parse_float_token(tokens[6], &command->rotation_deg)) {
        command->type = MAIX_COMMAND_TASK;
    }
    else {
        return MAIX_PARSE_FORMAT;
    }
    return MAIX_PARSE_OK;
}
