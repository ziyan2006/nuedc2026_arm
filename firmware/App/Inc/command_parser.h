#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ARM_COMMAND_INVALID = 0,
    ARM_COMMAND_ENABLE,
    ARM_COMMAND_DISABLE,
    ARM_COMMAND_GOTO,
    ARM_COMMAND_STATUS,
    ARM_COMMAND_STOP,
    ARM_COMMAND_ZERO_PREPARE,
    ARM_COMMAND_ZERO_CONFIRM,
    ARM_COMMAND_ZERO_TEMPORARY,
    ARM_COMMAND_ZERO_SAVE,
    ARM_COMMAND_MOTOR_DIAG_SHOULDER_PID,
    ARM_COMMAND_MOTOR_DIAG_SHOULDER_ACCEL,
    ARM_COMMAND_MOTOR_DIAG_SHOULDER_STATUS,
    ARM_COMMAND_MOTOR_DIAG_ELBOW_PID,
    ARM_COMMAND_MOTOR_TUNE_SHOULDER_RAM,
    ARM_COMMAND_MOTOR_TUNE_SHOULDER_ROM,
    ARM_COMMAND_MOTOR_TUNE_ELBOW_RAM,
    ARM_COMMAND_MOTOR_TUNE_ELBOW_SAVE,
    ARM_COMMAND_GRAVITY_STATUS,
    ARM_COMMAND_GRAVITY_ON,
    ARM_COMMAND_GRAVITY_OFF,
    ARM_COMMAND_GRAVITY_SET,
    ARM_COMMAND_LIFT_UP,
    ARM_COMMAND_LIFT_DOWN,
    ARM_COMMAND_LIFT_HOME,
    ARM_COMMAND_LIFT_STOP,
    ARM_COMMAND_LIFT_STATUS,
    ARM_COMMAND_LIFT_REFERENCE_TOP,
    ARM_COMMAND_LIFT_GO_TOP,
    ARM_COMMAND_LIFT_GO_BOTTOM,
    ARM_COMMAND_LIFT_HEIGHT,
    ARM_COMMAND_MAGNET_ON,
    ARM_COMMAND_MAGNET_OFF,
    ARM_COMMAND_MAGNET_STATUS,
    ARM_COMMAND_WRIST_ANGLE,
    ARM_COMMAND_WRIST_CENTER,
    ARM_COMMAND_WRIST_STATUS,
    ARM_COMMAND_PAPER_CALIBRATION_START,
    ARM_COMMAND_PAPER_CAPTURE,
    ARM_COMMAND_PAPER_CALIBRATION_STATUS,
    ARM_COMMAND_PAPER_CALIBRATION_SAVE,
    ARM_COMMAND_PAPER_CALIBRATION_CLEAR,
    ARM_COMMAND_PAPER_GOTO,
    ARM_COMMAND_HELP
} arm_command_type_t;

typedef enum {
    ARM_COMMAND_ELBOW_PID_POSITION = 0,
    ARM_COMMAND_ELBOW_PID_SPEED,
    ARM_COMMAND_ELBOW_PID_CURRENT
} arm_command_elbow_pid_loop_t;

typedef enum {
    ARM_COMMAND_PAPER_CORNER_LB = 0,
    ARM_COMMAND_PAPER_CORNER_RB,
    ARM_COMMAND_PAPER_CORNER_RT,
    ARM_COMMAND_PAPER_CORNER_LT
} arm_command_paper_corner_t;

typedef struct {
    arm_command_type_t type;
    float x_mm;
    float y_mm;
    uint8_t motor_pid_values[6];
    arm_command_elbow_pid_loop_t elbow_pid_loop;
    uint16_t elbow_pid_values[3];
    float gravity_link1_gain_deg;
    float gravity_link2_gain_deg;
    float gravity_max_bias_deg;
    float gravity_ramp_deg_per_s;
    int8_t gravity_sign;
    float lift_height_mm;
    float wrist_angle_deg;
    arm_command_paper_corner_t paper_corner;
} arm_command_t;

bool command_parse(const char *line, arm_command_t *command);

#endif
