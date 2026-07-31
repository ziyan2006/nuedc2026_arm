#include "rmds_protocol.h"

static uint8_t sum_bytes(const uint8_t *data, size_t length)
{
    uint8_t sum = 0u;
    size_t index;

    for (index = 0u; index < length; ++index) {
        sum = (uint8_t)(sum + data[index]);
    }
    return sum;
}

static bool response_valid(const uint8_t *frame, size_t length,
                           uint8_t motor_id, rmds_command_t command,
                           uint8_t data_length)
{
    return frame != NULL && length == (size_t)data_length + 6u &&
           frame[0] == RMDS_FRAME_HEADER && frame[1] == (uint8_t)command &&
           frame[2] == motor_id && frame[3] == data_length &&
           frame[4] == sum_bytes(frame, 4u) &&
           frame[length - 1u] == sum_bytes(&frame[5], data_length);
}

size_t rmds_build_simple(uint8_t motor_id, rmds_command_t command,
                         uint8_t *frame, size_t capacity)
{
    if (frame == NULL || capacity < 5u) {
        return 0u;
    }

    frame[0] = RMDS_FRAME_HEADER;
    frame[1] = (uint8_t)command;
    frame[2] = motor_id;
    frame[3] = 0u;
    frame[4] = sum_bytes(frame, 4u);
    return 5u;
}

size_t rmds_build_speed(uint8_t motor_id, int32_t speed_centidps,
                        uint8_t *frame, size_t capacity)
{
    uint32_t raw_speed = (uint32_t)speed_centidps;
    size_t index;

    if (frame == NULL || capacity < 10u) {
        return 0u;
    }

    frame[0] = RMDS_FRAME_HEADER;
    frame[1] = (uint8_t)RMDS_COMMAND_SPEED;
    frame[2] = motor_id;
    frame[3] = 4u;
    frame[4] = sum_bytes(frame, 4u);
    for (index = 0u; index < 4u; ++index) {
        frame[5u + index] = (uint8_t)(raw_speed >> (index * 8u));
    }
    frame[9] = sum_bytes(&frame[5], 4u);
    return 10u;
}

size_t rmds_build_single_turn_position(uint8_t motor_id,
                                       uint16_t target_angle_centideg,
                                       uint32_t max_speed_centidps,
                                       uint8_t direction, uint8_t *frame,
                                       size_t capacity)
{
    size_t index;

    if (frame == NULL || capacity < 14u || direction > 1u) {
        return 0u;
    }

    frame[0] = RMDS_FRAME_HEADER;
    frame[1] = (uint8_t)RMDS_COMMAND_SINGLE_TURN_POSITION;
    frame[2] = motor_id;
    frame[3] = 8u;
    frame[4] = sum_bytes(frame, 4u);
    frame[5] = direction;
    frame[6] = (uint8_t)target_angle_centideg;
    frame[7] = (uint8_t)(target_angle_centideg >> 8u);
    frame[8] = 0u;
    for (index = 0u; index < 4u; ++index) {
        frame[9u + index] = (uint8_t)(max_speed_centidps >> (index * 8u));
    }
    frame[13] = sum_bytes(&frame[5], 8u);
    return 14u;
}

size_t rmds_build_multi_turn_position(uint8_t motor_id, int64_t angle_centideg,
                                      uint32_t max_speed_centidegps,
                                      uint8_t *frame, size_t capacity)
{
    uint64_t raw_angle = (uint64_t)angle_centideg;
    size_t index;

    if (frame == NULL || capacity < RMDS_MAX_FRAME_LENGTH) {
        return 0u;
    }

    frame[0] = RMDS_FRAME_HEADER;
    frame[1] = (uint8_t)RMDS_COMMAND_MULTI_TURN_POSITION;
    frame[2] = motor_id;
    frame[3] = 12u;
    frame[4] = sum_bytes(frame, 4u);
    for (index = 0u; index < 8u; ++index) {
        frame[5u + index] = (uint8_t)(raw_angle >> (index * 8u));
    }
    for (index = 0u; index < 4u; ++index) {
        frame[13u + index] = (uint8_t)(max_speed_centidegps >> (index * 8u));
    }
    frame[17] = sum_bytes(&frame[5], 12u);
    return RMDS_MAX_FRAME_LENGTH;
}

bool rmds_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                 uint8_t motor_id, int64_t *angle_centideg)
{
    uint64_t raw = 0u;
    size_t index;

    if (angle_centideg == NULL || !response_valid(
            frame, length, motor_id, RMDS_COMMAND_READ_MULTI_TURN_ANGLE, 8u)) {
        return false;
    }
    for (index = 0u; index < 8u; ++index) {
        raw |= (uint64_t)frame[5u + index] << (index * 8u);
    }
    *angle_centideg = (int64_t)raw;
    return true;
}

bool rmds_parse_single_turn_angle(const uint8_t *frame, size_t length,
                                  uint8_t motor_id, uint16_t *angle_centideg)
{
    if (angle_centideg == NULL || !response_valid(
            frame, length, motor_id, RMDS_COMMAND_READ_SINGLE_TURN_ANGLE, 2u)) {
        return false;
    }

    *angle_centideg = (uint16_t)frame[5] | ((uint16_t)frame[6] << 8u);
    return true;
}

bool rmds_parse_status_1(const uint8_t *frame, size_t length,
                         uint8_t motor_id, int8_t *temperature_c,
                         uint16_t *bus_voltage_decivolts,
                         uint8_t *error_state)
{
    if (temperature_c == NULL || bus_voltage_decivolts == NULL ||
        error_state == NULL || !response_valid(
            frame, length, motor_id, RMDS_COMMAND_READ_STATUS_1, 7u)) {
        return false;
    }

    *temperature_c = (int8_t)frame[5];
    *bus_voltage_decivolts = (uint16_t)frame[7] |
                             ((uint16_t)frame[8] << 8u);
    *error_state = frame[11];
    return true;
}
