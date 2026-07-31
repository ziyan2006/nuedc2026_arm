#include "command_parser.h"

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMMAND_BUFFER_SIZE 96u
#define COMMAND_MAX_TOKENS 11u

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

static bool parse_paper_corner(const char *text,
                               arm_command_paper_corner_t *corner)
{
    if (strcmp(text, "LB") == 0) {
        *corner = ARM_COMMAND_PAPER_CORNER_LB;
        return true;
    }
    if (strcmp(text, "RB") == 0) {
        *corner = ARM_COMMAND_PAPER_CORNER_RB;
        return true;
    }
    if (strcmp(text, "RT") == 0) {
        *corner = ARM_COMMAND_PAPER_CORNER_RT;
        return true;
    }
    if (strcmp(text, "LT") == 0) {
        *corner = ARM_COMMAND_PAPER_CORNER_LT;
        return true;
    }
    return false;
}

static bool parse_pid_uint16(const char *text, uint16_t *value)
{
    char *end;
    unsigned long parsed;

    parsed = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || parsed > 2000u) {
        return false;
    }
    *value = (uint16_t)parsed;
    return true;
}

static bool parse_elbow_pid_loop(
    const char *text, arm_command_elbow_pid_loop_t *loop)
{
    if (strcmp(text, "POSITION") == 0) {
        *loop = ARM_COMMAND_ELBOW_PID_POSITION;
        return true;
    }
    if (strcmp(text, "SPEED") == 0) {
        *loop = ARM_COMMAND_ELBOW_PID_SPEED;
        return true;
    }
    if (strcmp(text, "CURRENT") == 0) {
        *loop = ARM_COMMAND_ELBOW_PID_CURRENT;
        return true;
    }
    return false;
}

static bool parse_sign(const char *text, int8_t *value)
{
    char *end;
    long parsed;

    if (text == NULL || value == NULL) {
        return false;
    }
    parsed = strtol(text, &end, 10);
    if (*text == '\0' || *end != '\0' || (parsed != -1 && parsed != 1)) {
        return false;
    }
    *value = (int8_t)parsed;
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
    memset(command->motor_pid_values, 0, sizeof(command->motor_pid_values));
    command->gravity_link1_gain_deg = 0.0f;
    command->gravity_link2_gain_deg = 0.0f;
    command->gravity_max_bias_deg = 0.0f;
    command->gravity_ramp_deg_per_s = 0.0f;
    command->gravity_sign = -1;
    command->lift_height_mm = 0.0f;
    command->wrist_angle_deg = 0.0f;
    command->paper_corner = ARM_COMMAND_PAPER_CORNER_LB;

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
    else if (token_count == 2u && strcmp(tokens[0], "ZERO") == 0 &&
             strcmp(tokens[1], "TEMPORARY") == 0) {
        command->type = ARM_COMMAND_ZERO_TEMPORARY;
    }
    else if (token_count == 2u && strcmp(tokens[0], "ZERO") == 0 &&
             strcmp(tokens[1], "SAVE") == 0) {
        command->type = ARM_COMMAND_ZERO_SAVE;
    }
    else if (token_count == 4u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "DIAG") == 0 &&
             strcmp(tokens[2], "SHOULDER") == 0 &&
             strcmp(tokens[3], "PID") == 0) {
        command->type = ARM_COMMAND_MOTOR_DIAG_SHOULDER_PID;
    }
    else if (token_count == 4u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "DIAG") == 0 &&
             strcmp(tokens[2], "SHOULDER") == 0 &&
             strcmp(tokens[3], "ACCEL") == 0) {
        command->type = ARM_COMMAND_MOTOR_DIAG_SHOULDER_ACCEL;
    }
    else if (token_count == 4u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "DIAG") == 0 &&
             strcmp(tokens[2], "SHOULDER") == 0 &&
             strcmp(tokens[3], "STATUS") == 0) {
        command->type = ARM_COMMAND_MOTOR_DIAG_SHOULDER_STATUS;
    }
    else if (token_count == 4u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "DIAG") == 0 &&
             strcmp(tokens[2], "ELBOW") == 0 &&
             strcmp(tokens[3], "PID") == 0) {
        command->type = ARM_COMMAND_MOTOR_DIAG_ELBOW_PID;
    }
    else if (token_count == 7u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "TUNE") == 0 &&
             strcmp(tokens[2], "ELBOW") == 0 &&
             parse_elbow_pid_loop(tokens[3], &command->elbow_pid_loop) &&
             parse_pid_uint16(tokens[4], &command->elbow_pid_values[0]) &&
             parse_pid_uint16(tokens[5], &command->elbow_pid_values[1]) &&
             parse_pid_uint16(tokens[6], &command->elbow_pid_values[2])) {
        command->type = ARM_COMMAND_MOTOR_TUNE_ELBOW_RAM;
    }
    else if (token_count == 5u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "TUNE") == 0 &&
             strcmp(tokens[2], "SAVE") == 0 &&
             strcmp(tokens[3], "ELBOW") == 0 &&
             strcmp(tokens[4], "CONFIRM") == 0) {
        command->type = ARM_COMMAND_MOTOR_TUNE_ELBOW_SAVE;
    }
    else if (token_count == 9u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "TUNE") == 0 &&
             strcmp(tokens[2], "SHOULDER") == 0 &&
             parse_uint8(tokens[3], &command->motor_pid_values[0]) &&
             parse_uint8(tokens[4], &command->motor_pid_values[1]) &&
             parse_uint8(tokens[5], &command->motor_pid_values[2]) &&
             parse_uint8(tokens[6], &command->motor_pid_values[3]) &&
             parse_uint8(tokens[7], &command->motor_pid_values[4]) &&
             parse_uint8(tokens[8], &command->motor_pid_values[5])) {
        command->type = ARM_COMMAND_MOTOR_TUNE_SHOULDER_RAM;
    }
    else if (token_count == 11u && strcmp(tokens[0], "MOTOR") == 0 &&
             strcmp(tokens[1], "TUNE") == 0 &&
             strcmp(tokens[2], "SAVE") == 0 &&
             strcmp(tokens[3], "SHOULDER") == 0 &&
             parse_uint8(tokens[4], &command->motor_pid_values[0]) &&
             parse_uint8(tokens[5], &command->motor_pid_values[1]) &&
             parse_uint8(tokens[6], &command->motor_pid_values[2]) &&
             parse_uint8(tokens[7], &command->motor_pid_values[3]) &&
             parse_uint8(tokens[8], &command->motor_pid_values[4]) &&
             parse_uint8(tokens[9], &command->motor_pid_values[5]) &&
             strcmp(tokens[10], "CONFIRM") == 0) {
        command->type = ARM_COMMAND_MOTOR_TUNE_SHOULDER_ROM;
    }
    else if (token_count == 2u && strcmp(tokens[0], "GRAVITY") == 0 &&
             strcmp(tokens[1], "STATUS") == 0) {
        command->type = ARM_COMMAND_GRAVITY_STATUS;
    }
    else if (token_count == 2u && strcmp(tokens[0], "GRAVITY") == 0 &&
             strcmp(tokens[1], "ON") == 0) {
        command->type = ARM_COMMAND_GRAVITY_ON;
    }
    else if (token_count == 2u && strcmp(tokens[0], "GRAVITY") == 0 &&
             strcmp(tokens[1], "OFF") == 0) {
        command->type = ARM_COMMAND_GRAVITY_OFF;
    }
    else if (token_count == 7u && strcmp(tokens[0], "GRAVITY") == 0 &&
             strcmp(tokens[1], "SET") == 0 &&
             parse_finite_float(tokens[2], &command->gravity_link1_gain_deg) &&
             parse_finite_float(tokens[3], &command->gravity_link2_gain_deg) &&
             parse_finite_float(tokens[4], &command->gravity_max_bias_deg) &&
             parse_finite_float(tokens[5], &command->gravity_ramp_deg_per_s) &&
             parse_sign(tokens[6], &command->gravity_sign)) {
        command->type = ARM_COMMAND_GRAVITY_SET;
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
             strcmp(tokens[1], "HOME") == 0) {
        command->type = ARM_COMMAND_LIFT_HOME;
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
             strcmp(tokens[1], "REFERENCE") == 0 && strcmp(tokens[2], "TOP") == 0) {
        command->type = ARM_COMMAND_LIFT_REFERENCE_TOP;
    }
    else if (token_count == 3u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "GO") == 0 && strcmp(tokens[2], "TOP") == 0) {
        command->type = ARM_COMMAND_LIFT_GO_TOP;
    }
    else if (token_count == 3u && strcmp(tokens[0], "LIFT") == 0 &&
             strcmp(tokens[1], "GO") == 0 && strcmp(tokens[2], "BOTTOM") == 0) {
        command->type = ARM_COMMAND_LIFT_GO_BOTTOM;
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
    else if (token_count == 3u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "ANGLE") == 0 &&
             parse_finite_float(tokens[2], &command->wrist_angle_deg) &&
             command->wrist_angle_deg >= 0.0f &&
             command->wrist_angle_deg <= 270.0f) {
        command->type = ARM_COMMAND_WRIST_ANGLE;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "CENTER") == 0) {
        command->type = ARM_COMMAND_WRIST_CENTER;
    }
    else if (token_count == 2u && strcmp(tokens[0], "WRIST") == 0 &&
             strcmp(tokens[1], "STATUS") == 0) {
        command->type = ARM_COMMAND_WRIST_STATUS;
    }
    else if (token_count == 3u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "CALIBRATION") == 0 &&
             strcmp(tokens[2], "START") == 0) {
        command->type = ARM_COMMAND_PAPER_CALIBRATION_START;
    }
    else if (token_count == 3u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "CAPTURE") == 0 &&
             parse_paper_corner(tokens[2], &command->paper_corner)) {
        command->type = ARM_COMMAND_PAPER_CAPTURE;
    }
    else if (token_count == 3u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "CALIBRATION") == 0 &&
             strcmp(tokens[2], "STATUS") == 0) {
        command->type = ARM_COMMAND_PAPER_CALIBRATION_STATUS;
    }
    else if (token_count == 3u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "CALIBRATION") == 0 &&
             strcmp(tokens[2], "SAVE") == 0) {
        command->type = ARM_COMMAND_PAPER_CALIBRATION_SAVE;
    }
    else if (token_count == 3u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "CALIBRATION") == 0 &&
             strcmp(tokens[2], "CLEAR") == 0) {
        command->type = ARM_COMMAND_PAPER_CALIBRATION_CLEAR;
    }
    else if (token_count == 4u && strcmp(tokens[0], "PAPER") == 0 &&
             strcmp(tokens[1], "GOTO") == 0 &&
             parse_finite_float(tokens[2], &command->x_mm) &&
             parse_finite_float(tokens[3], &command->y_mm)) {
        command->type = ARM_COMMAND_PAPER_GOTO;
    }
    else if (token_count == 3u && strcmp(tokens[0], "GOTO") == 0 &&
             parse_finite_float(tokens[1], &command->x_mm) &&
             parse_finite_float(tokens[2], &command->y_mm)) {
        command->type = ARM_COMMAND_GOTO;
    }
    return command->type != ARM_COMMAND_INVALID;
}
