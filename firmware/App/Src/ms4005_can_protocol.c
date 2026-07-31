#include "ms4005_can_protocol.h"

#include <string.h>

static uint8_t ms4005_setting_pid_id(
    ms4005_control_parameter_t parameter)
{
    switch (parameter) {
    case MS4005_CONTROL_PARAMETER_POSITION_PID:
        return 0xA0u;
    case MS4005_CONTROL_PARAMETER_SPEED_PID:
        return 0xA4u;
    case MS4005_CONTROL_PARAMETER_CURRENT_PID:
        return 0xA8u;
    default:
        return 0u;
    }
}

uint16_t ms4005_can_standard_id(uint8_t motor_id)
{
    if (motor_id == 0u || motor_id > 32u) {
        return 0u;
    }
    return (uint16_t)(MS4005_CAN_STANDARD_ID_BASE + motor_id);
}

bool ms4005_can_build_simple(ms4005_can_command_t command,
                             uint8_t *frame, size_t capacity)
{
    if (frame == NULL || capacity < MS4005_CAN_FRAME_LENGTH) {
        return false;
    }

    memset(frame, 0, MS4005_CAN_FRAME_LENGTH);
    frame[0] = (uint8_t)command;
    return true;
}

bool ms4005_can_build_multi_turn_position(uint16_t max_speed_dps,
                                           int32_t angle_centideg,
                                           uint8_t *frame, size_t capacity)
{
    uint32_t raw_angle = (uint32_t)angle_centideg;

    if (!ms4005_can_build_simple(MS4005_CAN_COMMAND_MULTI_TURN_POSITION,
                                 frame, capacity)) {
        return false;
    }

    frame[2] = (uint8_t)max_speed_dps;
    frame[3] = (uint8_t)(max_speed_dps >> 8u);
    frame[4] = (uint8_t)raw_angle;
    frame[5] = (uint8_t)(raw_angle >> 8u);
    frame[6] = (uint8_t)(raw_angle >> 16u);
    frame[7] = (uint8_t)(raw_angle >> 24u);
    return true;
}

bool ms4005_can_build_read_setting_pid(
    ms4005_control_parameter_t parameter, uint8_t *frame, size_t capacity)
{
    const uint8_t parameter_id = ms4005_setting_pid_id(parameter);

    if (parameter_id == 0u || frame == NULL ||
        capacity < MS4005_CAN_FRAME_LENGTH) {
        return false;
    }

    memset(frame, 0, MS4005_CAN_FRAME_LENGTH);
    frame[0] = 0x40u;
    frame[1] = parameter_id;
    return true;
}

bool ms4005_can_parse_setting_pid(
    const uint8_t *frame, size_t length,
    ms4005_control_parameter_t expected_parameter,
    ms4005_pid_parameters_t *parameters)
{
    const uint8_t parameter_id = ms4005_setting_pid_id(expected_parameter);

    if (parameter_id == 0u || frame == NULL || parameters == NULL ||
        length != MS4005_CAN_FRAME_LENGTH || frame[0] != 0x40u ||
        frame[1] != parameter_id) {
        return false;
    }

    parameters->kp = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8u);
    parameters->ki = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8u);
    parameters->kd = (uint16_t)frame[6] | ((uint16_t)frame[7] << 8u);
    return true;
}

bool ms4005_can_build_write_setting_pid(
    ms4005_control_parameter_t parameter,
    const ms4005_pid_parameters_t *parameters,
    uint8_t *frame, size_t capacity)
{
    const uint8_t parameter_id = ms4005_setting_pid_id(parameter);

    if (parameter_id == 0u || parameters == NULL || frame == NULL ||
        capacity < MS4005_CAN_FRAME_LENGTH || parameters->kp > 2000u ||
        parameters->ki > 2000u || parameters->kd > 2000u) {
        return false;
    }

    frame[0] = 0x42u;
    frame[1] = parameter_id;
    frame[2] = (uint8_t)parameters->kp;
    frame[3] = (uint8_t)(parameters->kp >> 8u);
    frame[4] = (uint8_t)parameters->ki;
    frame[5] = (uint8_t)(parameters->ki >> 8u);
    frame[6] = (uint8_t)parameters->kd;
    frame[7] = (uint8_t)(parameters->kd >> 8u);
    return true;
}

bool ms4005_can_parse_write_setting_pid(
    const uint8_t *frame, size_t length,
    ms4005_control_parameter_t expected_parameter,
    ms4005_pid_parameters_t *parameters)
{
    const uint8_t parameter_id = ms4005_setting_pid_id(expected_parameter);

    if (parameter_id == 0u || frame == NULL || parameters == NULL ||
        length != MS4005_CAN_FRAME_LENGTH || frame[0] != 0x42u ||
        frame[1] != parameter_id) {
        return false;
    }

    parameters->kp = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8u);
    parameters->ki = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8u);
    parameters->kd = (uint16_t)frame[6] | ((uint16_t)frame[7] << 8u);
    return true;
}

bool ms4005_can_build_save_settings(uint8_t *frame, size_t capacity)
{
    if (frame == NULL || capacity < MS4005_CAN_FRAME_LENGTH) {
        return false;
    }
    memset(frame, 0, MS4005_CAN_FRAME_LENGTH);
    frame[0] = 0x44u;
    frame[1] = 0x05u;
    frame[2] = 0xFAu;
    return true;
}

bool ms4005_can_parse_save_settings(const uint8_t *frame, size_t length)
{
    return frame != NULL && length == MS4005_CAN_FRAME_LENGTH &&
           frame[0] == 0x44u && frame[1] == 0x05u && frame[2] == 0x01u;
}

bool ms4005_can_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                        int64_t *angle_centideg)
{
    uint64_t raw = 0u;
    size_t index;

    if (frame == NULL || angle_centideg == NULL ||
        length != MS4005_CAN_FRAME_LENGTH ||
        frame[0] != (uint8_t)MS4005_CAN_COMMAND_READ_MULTI_TURN_ANGLE) {
        return false;
    }

    for (index = 0u; index < 7u; ++index) {
        raw |= (uint64_t)frame[1u + index] << (index * 8u);
    }
    if ((frame[7] & 0x80u) != 0u) {
        raw |= 0xFF00000000000000ULL;
    }
    *angle_centideg = (int64_t)raw;
    return true;
}

bool ms4005_can_parse_status_1(const uint8_t *frame, size_t length,
                                int8_t *temperature_c,
                                int16_t *bus_voltage_centivolts,
                                int16_t *bus_current_centiamps,
                                uint8_t *motor_state, uint8_t *error_state)
{
    uint16_t voltage;
    uint16_t current;

    if (frame == NULL || temperature_c == NULL ||
        bus_voltage_centivolts == NULL || bus_current_centiamps == NULL ||
        motor_state == NULL || error_state == NULL ||
        length != MS4005_CAN_FRAME_LENGTH ||
        frame[0] != (uint8_t)MS4005_CAN_COMMAND_READ_STATUS_1) {
        return false;
    }

    voltage = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8u);
    current = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8u);
    *temperature_c = (int8_t)frame[1];
    *bus_voltage_centivolts = (int16_t)voltage;
    *bus_current_centiamps = (int16_t)current;
    *motor_state = frame[6];
    *error_state = frame[7];
    return true;
}

bool ms4005_can_parse_status_2(const uint8_t *frame, size_t length,
                                ms4005_can_command_t command,
                                int8_t *temperature_c, int16_t *output_power,
                                int16_t *speed_dps, uint16_t *encoder)
{
    uint16_t raw_power;
    uint16_t raw_speed;

    if (frame == NULL || temperature_c == NULL || output_power == NULL ||
        speed_dps == NULL || encoder == NULL ||
        length != MS4005_CAN_FRAME_LENGTH || frame[0] != (uint8_t)command) {
        return false;
    }

    raw_power = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8u);
    raw_speed = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8u);
    *temperature_c = (int8_t)frame[1];
    *output_power = (int16_t)raw_power;
    *speed_dps = (int16_t)raw_speed;
    *encoder = (uint16_t)frame[6] | ((uint16_t)frame[7] << 8u);
    return true;
}
