#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#include <stdbool.h>

typedef enum {
    ARM_COMMAND_INVALID = 0,
    ARM_COMMAND_ENABLE,
    ARM_COMMAND_DISABLE,
    ARM_COMMAND_GOTO,
    ARM_COMMAND_STATUS,
    ARM_COMMAND_STOP,
    ARM_COMMAND_ZERO_PREPARE,
    ARM_COMMAND_ZERO_CONFIRM,
    ARM_COMMAND_HELP
} arm_command_type_t;

typedef struct {
    arm_command_type_t type;
    float x_mm;
    float y_mm;
} arm_command_t;

bool command_parse(const char *line, arm_command_t *command);

#endif
