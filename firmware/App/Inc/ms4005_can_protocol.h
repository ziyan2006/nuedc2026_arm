#ifndef MS4005_CAN_PROTOCOL_H
#define MS4005_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MS4005_CAN_FRAME_LENGTH 8u
#define MS4005_CAN_STANDARD_ID_BASE 0x140u

typedef enum {
    MS4005_CAN_COMMAND_MOTOR_OFF = 0x80u,
    MS4005_CAN_COMMAND_MOTOR_STOP = 0x81u,
    MS4005_CAN_COMMAND_MOTOR_RUN = 0x88u,
    MS4005_CAN_COMMAND_READ_MULTI_TURN_ANGLE = 0x92u,
    MS4005_CAN_COMMAND_READ_SINGLE_TURN_ANGLE = 0x94u,
    MS4005_CAN_COMMAND_READ_STATUS_1 = 0x9Au,
    MS4005_CAN_COMMAND_CLEAR_FAULTS = 0x9Bu,
    MS4005_CAN_COMMAND_READ_STATUS_2 = 0x9Cu,
    MS4005_CAN_COMMAND_MULTI_TURN_POSITION = 0xA4u
} ms4005_can_command_t;

typedef enum {
    MS4005_CONTROL_PARAMETER_POSITION_PID = 0x0Au,
    MS4005_CONTROL_PARAMETER_SPEED_PID = 0x0Bu,
    MS4005_CONTROL_PARAMETER_CURRENT_PID = 0x0Cu
} ms4005_control_parameter_t;

typedef struct {
    uint16_t kp;
    uint16_t ki;
    uint16_t kd;
} ms4005_pid_parameters_t;

uint16_t ms4005_can_standard_id(uint8_t motor_id);
bool ms4005_can_build_simple(ms4005_can_command_t command,
                             uint8_t *frame, size_t capacity);
bool ms4005_can_build_multi_turn_position(uint16_t max_speed_dps,
                                           int32_t angle_centideg,
                                           uint8_t *frame, size_t capacity);
bool ms4005_can_build_read_setting_pid(
    ms4005_control_parameter_t parameter, uint8_t *frame, size_t capacity);
bool ms4005_can_parse_setting_pid(
    const uint8_t *frame, size_t length,
    ms4005_control_parameter_t expected_parameter,
    ms4005_pid_parameters_t *parameters);
bool ms4005_can_build_write_setting_pid(
    ms4005_control_parameter_t parameter,
    const ms4005_pid_parameters_t *parameters,
    uint8_t *frame, size_t capacity);
bool ms4005_can_parse_write_setting_pid(
    const uint8_t *frame, size_t length,
    ms4005_control_parameter_t expected_parameter,
    ms4005_pid_parameters_t *parameters);
bool ms4005_can_build_save_settings(uint8_t *frame, size_t capacity);
bool ms4005_can_parse_save_settings(const uint8_t *frame, size_t length);
bool ms4005_can_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                        int64_t *angle_centideg);
bool ms4005_can_parse_status_1(const uint8_t *frame, size_t length,
                                int8_t *temperature_c,
                                int16_t *bus_voltage_centivolts,
                                int16_t *bus_current_centiamps,
                                uint8_t *motor_state, uint8_t *error_state);
bool ms4005_can_parse_status_2(const uint8_t *frame, size_t length,
                                ms4005_can_command_t command,
                                int8_t *temperature_c, int16_t *output_power,
                                int16_t *speed_dps, uint16_t *encoder);

#endif
