#include "ky_rs485_protocol.h"

#define KY_RS485_HEADER 0x3Eu
#define KY_RS485_COMMAND_ENABLE 0x88u
#define KY_RS485_COMMAND_DISABLE 0x80u
#define KY_RS485_COMMAND_STOP 0x81u
#define KY_RS485_COMMAND_SET_ZERO 0x95u
#define KY_RS485_COMMAND_READ_MULTI_TURN_ANGLE 0x92u
#define KY_RS485_COMMAND_POSITION 0xA4u

static uint8_t checksum(const uint8_t *data, size_t length)
{
    uint8_t result = 0u;
    size_t index;

    for (index = 0u; index < length; ++index) {
        result = (uint8_t)(result + data[index]);
    }
    return result;
}

static size_t build_frame(uint8_t command, uint8_t motor_id, const uint8_t *data,
                          size_t data_length, uint8_t *frame, size_t capacity)
{
    size_t index;
    const size_t length = 5u + data_length + (data_length > 0u ? 1u : 0u);

    if (motor_id == 0u || data_length > 100u || frame == NULL || capacity < length ||
        (data_length > 0u && data == NULL)) {
        return 0u;
    }
    frame[0] = KY_RS485_HEADER;
    frame[1] = command;
    frame[2] = motor_id;
    frame[3] = (uint8_t)data_length;
    frame[4] = checksum(frame, 4u);
    for (index = 0u; index < data_length; ++index) {
        frame[index + 5u] = data[index];
    }
    if (data_length > 0u) {
        frame[length - 1u] = checksum(data, data_length);
    }
    return length;
}

static size_t build_simple(uint8_t command, uint8_t motor_id, uint8_t *frame,
                           size_t capacity)
{
    return build_frame(command, motor_id, NULL, 0u, frame, capacity);
}

size_t ky_rs485_build_enable(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return build_simple(KY_RS485_COMMAND_ENABLE, motor_id, frame, capacity);
}

size_t ky_rs485_build_disable(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return build_simple(KY_RS485_COMMAND_DISABLE, motor_id, frame, capacity);
}

size_t ky_rs485_build_stop(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return build_simple(KY_RS485_COMMAND_STOP, motor_id, frame, capacity);
}

size_t ky_rs485_build_set_zero(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return build_simple(KY_RS485_COMMAND_SET_ZERO, motor_id, frame, capacity);
}

size_t ky_rs485_build_read_multi_turn_angle(uint8_t motor_id, uint8_t *frame,
                                             size_t capacity)
{
    return build_simple(KY_RS485_COMMAND_READ_MULTI_TURN_ANGLE, motor_id, frame, capacity);
}

size_t ky_rs485_build_position(uint8_t motor_id, int64_t target_centideg,
                               uint32_t max_speed_centideg_per_second,
                               uint8_t *frame, size_t capacity)
{
    uint64_t raw_angle = (uint64_t)target_centideg;
    uint32_t raw_speed = max_speed_centideg_per_second;
    uint8_t data[12];
    size_t index;

    for (index = 0u; index < 8u; ++index) {
        data[index] = (uint8_t)(raw_angle >> (index * 8u));
    }
    for (index = 0u; index < 4u; ++index) {
        data[index + 8u] = (uint8_t)(raw_speed >> (index * 8u));
    }
    return build_frame(KY_RS485_COMMAND_POSITION, motor_id, data, sizeof(data), frame,
                       capacity);
}

bool ky_rs485_parse_frame(const uint8_t *frame, size_t length,
                          ky_rs485_frame_t *parsed)
{
    size_t expected_length;
    const size_t data_length = length >= 4u ? frame[3] : 0u;

    if (frame == NULL || parsed == NULL || length < 5u || frame[0] != KY_RS485_HEADER ||
        checksum(frame, 4u) != frame[4]) {
        return false;
    }
    expected_length = 5u + data_length + (data_length > 0u ? 1u : 0u);
    if (length != expected_length ||
        (data_length > 0u && checksum(&frame[5], data_length) != frame[length - 1u])) {
        return false;
    }
    parsed->command = frame[1];
    parsed->motor_id = frame[2];
    parsed->data = data_length > 0u ? &frame[5] : NULL;
    parsed->data_length = data_length;
    return true;
}

bool ky_rs485_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                     int64_t *angle_centideg)
{
    ky_rs485_frame_t parsed;
    uint64_t raw_angle = 0u;
    size_t index;

    if (angle_centideg == NULL || !ky_rs485_parse_frame(frame, length, &parsed) ||
        parsed.command != KY_RS485_COMMAND_READ_MULTI_TURN_ANGLE ||
        parsed.data_length != 8u) {
        return false;
    }
    for (index = 0u; index < parsed.data_length; ++index) {
        raw_angle |= (uint64_t)parsed.data[index] << (index * 8u);
    }
    *angle_centideg = (int64_t)raw_angle;
    return true;
}
