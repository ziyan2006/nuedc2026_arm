#include "command_parser.h"

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMMAND_BUFFER_SIZE 96u
#define COMMAND_MAX_TOKENS 6u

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

static bool parse_uint8(const char *text, uint8_t *value)
{
    char *end;
    unsigned long parsed;

    parsed = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || parsed > 255u) {
        return false;
    }
    *value = (uint8_t)parsed;
    return true;
}

static bool parse_joint(const char *text, arm_command_joint_t *joint)
{
    if (strcmp(text, "SHOULDER") == 0) {
        *joint = ARM_COMMAND_JOINT_SHOULDER;
        return true;
    }
    if (strcmp(text, "ELBOW") == 0) {
        *joint = ARM_COMMAND_JOINT_ELBOW;
        return true;
    }
    return false;
}

static bool parse_pid_field(const char *loop, const char *term,
                            arm_command_pid_field_t *field)
{
    if (strcmp(loop, "SPEED") == 0 && strcmp(term, "KP") == 0) {
        *field = ARM_COMMAND_PID_SPEED_KP;
        return true;
    }
    if (strcmp(loop, "SPEED") == 0 && strcmp(term, "KI") == 0) {
        *field = ARM_COMMAND_PID_SPEED_KI;
        return true;
    }
    if (strcmp(loop, "POSITION") == 0 && strcmp(term, "KP") == 0) {
        *field = ARM_COMMAND_PID_POSITION_KP;
        return true;
    }
    if (strcmp(loop, "POSITION") == 0 && strcmp(term, "KI") == 0) {
        *field = ARM_COMMAND_PID_POSITION_KI;
        return true;
    }
    return false;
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
    command->joint = ARM_COMMAND_JOINT_SHOULDER;
    command->pid_field = ARM_COMMAND_PID_SPEED_KP;
    command->pid_value = 0u;
    command->lift_height_mm = 0.0f;
    command->wrist_target_deg = 0.0f;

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
    else if (token_count == 3u && strcmp(tokens[0], "PID") == 0 &&
             strcmp(tokens[1], "GET") == 0 &&
             parse_joint(tokens[2], &command->joint)) {
        command->type = ARM_COMMAND_PID_GET;
    }
    else if (token_count == 6u && strcmp(tokens[0], "PID") == 0 &&
             strcmp(tokens[1], "SET") == 0 &&
             parse_joint(tokens[2], &command->joint) &&
             parse_pid_field(tokens[3], tokens[4], &command->pid_field) &&
             parse_uint8(tokens[5], &command->pid_value)) {
        command->type = ARM_COMMAND_PID_SET;
    }
    else if (token_count == 4u && strcmp(tokens[0], "PID") == 0 &&
             strcmp(tokens[1], "SAVE") == 0 &&
             parse_joint(tokens[2], &command->joint) &&
             strcmp(tokens[3], "CONFIRM") == 0) {
        command->type = ARM_COMMAND_PID_SAVE;
    }
    else if (token_count == 2u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "UP") == 0) {
        command->type = ARM_COMMAND_LIFT_UP;
    }
    else if (token_count == 2u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "DOWN") == 0) {
        command->type = ARM_COMMAND_LIFT_DOWN;
    }
    else if (token_count == 2u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "STOP") == 0) {
        command->type = ARM_COMMAND_LIFT_STOP;
    }
    else if (token_count == 2u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "STATUS") == 0) {
        command->type = ARM_COMMAND_LIFT_STATUS;
    }
    else if (token_count == 3u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "HEIGHT") == 0 &&
             parse_finite_float(tokens[2], &command->lift_height_mm)) {
        command->type = ARM_COMMAND_LIFT_HEIGHT;
    }
    else if (token_count == 2u && strcmp(tokens[0], "MAGNET") == 0 &&
             strcmp(tokens[1], "ON") == 0) {
        command->type = ARM_COMMAND_MAGNET_ON;
    }
    else if (token_count == 2u && strcmp(tokens[0], "MAGNET") == 0 &&
             strcmp(tokens[1], "OFF") == 0) {
        command->type = ARM_COMMAND_MAGNET_OFF;
    }
    else if (token_count == 2u && strcmp(tokens[0], "MAGNET") == 0 &&
             strcmp(tokens[1], "STATUS") == 0) {
        command->type = ARM_COMMAND_MAGNET_STATUS;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "ENABLE") == 0) {
        command->type = ARM_COMMAND_WRIST_ENABLE;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "DISABLE") == 0) {
        command->type = ARM_COMMAND_WRIST_DISABLE;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "STOP") == 0) {
        command->type = ARM_COMMAND_WRIST_STOP;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "STATUS") == 0) {
        command->type = ARM_COMMAND_WRIST_STATUS;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "ZERO") == 0) {
        command->type = ARM_COMMAND_WRIST_ZERO;
    }
    else if (token_count == 3u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "GOTO") == 0 &&
             parse_finite_float(tokens[2], &command->wrist_target_deg)) {
        command->type = ARM_COMMAND_WRIST_GOTO;
    }
    else if (token_count == 3u && strcmp(tokens[0], "GOTO") == 0 &&
             parse_finite_float(tokens[1], &command->x_mm) &&
             parse_finite_float(tokens[2], &command->y_mm)) {
        command->type = ARM_COMMAND_GOTO;
    }
    return command->type != ARM_COMMAND_INVALID;
}
