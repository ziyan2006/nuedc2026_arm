#include "command_parser.h"

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMMAND_BUFFER_SIZE 96u
#define COMMAND_MAX_TOKENS 4u

static size_t tokenize(char *buffer, char **tokens, size_t token_capacity)
{
    char *cursor = buffer;
    size_t count = 0u;

    while (*cursor != '\0') {
        while (isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count >= token_capacity) {
            return token_capacity + 1u;
        }
        tokens[count++] = cursor;
        while (*cursor != '\0' && !isspace((unsigned char)*cursor)) {
            *cursor = (char)toupper((unsigned char)*cursor);
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor++ = '\0';
        }
    }
    return count;
}

static bool parse_finite_float(const char *text, float *value)
{
    char *end;
    float parsed;

    parsed = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

bool command_parse(const char *line, arm_command_t *command)
{
    char buffer[COMMAND_BUFFER_SIZE];
    char *tokens[COMMAND_MAX_TOKENS];
    size_t length;
    size_t token_count;

    if (line == NULL || command == NULL) {
        return false;
    }
    length = strlen(line);
    if (length == 0u || length >= sizeof(buffer)) {
        return false;
    }
    memcpy(buffer, line, length + 1u);
    token_count = tokenize(buffer, tokens, COMMAND_MAX_TOKENS);
    command->type = ARM_COMMAND_INVALID;
    command->x_mm = 0.0f;
    command->y_mm = 0.0f;

    if (token_count == 1u && strcmp(tokens[0], "ENABLE") == 0) {
        command->type = ARM_COMMAND_ENABLE;
    }
    else if (token_count == 1u && strcmp(tokens[0], "DISABLE") == 0) {
        command->type = ARM_COMMAND_DISABLE;
    }
    else if (token_count == 1u && strcmp(tokens[0], "STATUS") == 0) {
        command->type = ARM_COMMAND_STATUS;
    }
    else if (token_count == 1u && strcmp(tokens[0], "STOP") == 0) {
        command->type = ARM_COMMAND_STOP;
    }
    else if (token_count == 1u && strcmp(tokens[0], "HELP") == 0) {
        command->type = ARM_COMMAND_HELP;
    }
    else if (token_count == 2u && strcmp(tokens[0], "ZERO") == 0 &&
             strcmp(tokens[1], "PREPARE") == 0) {
        command->type = ARM_COMMAND_ZERO_PREPARE;
    }
    else if (token_count == 2u && strcmp(tokens[0], "ZERO") == 0 &&
             strcmp(tokens[1], "CONFIRM") == 0) {
        command->type = ARM_COMMAND_ZERO_CONFIRM;
    }
    else if (token_count == 3u && strcmp(tokens[0], "GOTO") == 0 &&
             parse_finite_float(tokens[1], &command->x_mm) &&
             parse_finite_float(tokens[2], &command->y_mm)) {
        command->type = ARM_COMMAND_GOTO;
    }
    return command->type != ARM_COMMAND_INVALID;
}
