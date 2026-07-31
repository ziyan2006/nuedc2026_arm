#include "f32c_protocol.h"

#define F32C_FRAME_HEADER 0x7Au
#define F32C_FRAME_TAIL 0x7Bu

static size_t f32c_build_frame(uint8_t motor_id, uint8_t function,
                               const uint8_t *data, size_t data_length,
                               uint8_t *frame, size_t capacity)
{
    size_t index;
    const size_t frame_length = data_length + 5u;

    if (frame == NULL || capacity < frame_length ||
        (data_length > 0u && data == NULL)) {
        return 0u;
    }

    frame[0] = F32C_FRAME_HEADER;
    frame[1] = motor_id;
    frame[2] = function;
    for (index = 0u; index < data_length; ++index) {
        frame[index + 3u] = data[index];
    }
    frame[data_length + 3u] = f32c_bcc(frame, data_length + 3u);
    frame[data_length + 4u] = F32C_FRAME_TAIL;
    return frame_length;
}

uint8_t f32c_bcc(const uint8_t *data, size_t length)
{
    uint8_t checksum = 0u;
    size_t index;

    if (data == NULL) {
        return 0u;
    }
    for (index = 0u; index < length; ++index) {
        checksum ^= data[index];
    }
    return checksum;
}

size_t f32c_build_enable(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x06u, NULL, 0u, frame, capacity);
}

size_t f32c_build_disable(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x05u, NULL, 0u, frame, capacity);
}

size_t f32c_build_mode(uint8_t motor_id, uint16_t mode, uint8_t *frame, size_t capacity)
{
    const uint8_t data[2] = {(uint8_t)(mode >> 8), (uint8_t)mode};
    return f32c_build_frame(motor_id, 0x00u, data, sizeof(data), frame, capacity);
}

size_t f32c_build_speed(uint8_t motor_id, int16_t rpm, uint8_t *frame, size_t capacity)
{
    const uint16_t raw = (uint16_t)rpm;
    const uint8_t data[2] = {(uint8_t)(raw >> 8), (uint8_t)raw};
    return f32c_build_frame(motor_id, 0x01u, data, sizeof(data), frame, capacity);
}

size_t f32c_build_position(uint8_t motor_id, int32_t angle_tenths,
                           uint8_t *frame, size_t capacity)
{
    const uint32_t raw = (uint32_t)angle_tenths;
    const uint8_t data[4] = {
        (uint8_t)(raw >> 24),
        (uint8_t)(raw >> 16),
        (uint8_t)(raw >> 8),
        (uint8_t)raw
    };
    return f32c_build_frame(motor_id, 0x02u, data, sizeof(data), frame, capacity);
}

size_t f32c_build_feedback_request(uint8_t motor_id, f32c_feedback_type_t type,
                                   uint8_t *frame, size_t capacity)
{
    const uint8_t data = (uint8_t)type;

    if (type > F32C_FEEDBACK_BUS_VOLTAGE) {
        return 0u;
    }
    return f32c_build_frame(motor_id, 0x0Eu, &data, 1u, frame, capacity);
}

size_t f32c_build_clear_turns(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x09u, NULL, 0u, frame, capacity);
}

size_t f32c_build_set_zero(uint8_t motor_id, uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x0Au, NULL, 0u, frame, capacity);
}

size_t f32c_build_parameters_request(uint8_t motor_id,
                                     uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x0Cu, NULL, 0u, frame, capacity);
}

size_t f32c_build_pid(uint8_t motor_id, f32c_pid_field_t field, uint8_t value,
                      uint8_t *frame, size_t capacity)
{
    static const uint8_t functions[] = {0x0Fu, 0x10u, 0x11u, 0x12u};
    const uint16_t raw = value == 0u ? 0u : (uint16_t)value + 1u;
    const uint8_t data[2] = {(uint8_t)(raw >> 8), (uint8_t)raw};

    if ((unsigned int)field >= sizeof(functions)) {
        return 0u;
    }
    return f32c_build_frame(motor_id, functions[field], data, sizeof(data),
                            frame, capacity);
}

size_t f32c_build_save_parameters(uint8_t motor_id,
                                  uint8_t *frame, size_t capacity)
{
    return f32c_build_frame(motor_id, 0x08u, NULL, 0u, frame, capacity);
}

bool f32c_parse_feedback(const uint8_t *frame, size_t length, f32c_feedback_t *feedback)
{
    uint32_t raw;

    if (frame == NULL || feedback == NULL || length != 9u ||
        frame[0] != F32C_FRAME_HEADER || frame[8] != F32C_FRAME_TAIL ||
        frame[7] != f32c_bcc(frame, 7u) ||
        frame[2] > (uint8_t)F32C_FEEDBACK_BUS_VOLTAGE) {
        return false;
    }

    raw = ((uint32_t)frame[3] << 24) |
          ((uint32_t)frame[4] << 16) |
          ((uint32_t)frame[5] << 8) |
          (uint32_t)frame[6];
    feedback->motor_id = frame[1];
    feedback->type = (f32c_feedback_type_t)frame[2];
    feedback->value = (int32_t)raw;
    return true;
}

bool f32c_parse_feedback_at(const uint8_t *buffer, size_t length, size_t offset,
                            f32c_feedback_t *feedback)
{
    if (buffer == NULL || feedback == NULL || offset > length || length - offset < 9u) {
        return false;
    }
    return f32c_parse_feedback(&buffer[offset], 9u, feedback);
}

f32c_feedback_type_t f32c_next_angle_feedback_type(
    f32c_feedback_type_t current_type)
{
    return current_type == F32C_FEEDBACK_TOTAL_ANGLE
        ? F32C_FEEDBACK_MECHANICAL_ANGLE
        : F32C_FEEDBACK_TOTAL_ANGLE;
}

bool f32c_parse_parameters(const uint8_t *frame, size_t length,
                           f32c_parameters_t *parameters)
{
    if (frame == NULL || parameters == NULL || length != 20u ||
        frame[0] != F32C_FRAME_HEADER || frame[19] != F32C_FRAME_TAIL ||
        frame[18] != f32c_bcc(frame, 18u)) {
        return false;
    }

    parameters->motor_id = frame[1];
    parameters->speed_kp = frame[14];
    parameters->speed_ki = frame[15];
    parameters->position_kp = frame[16];
    parameters->position_ki = frame[17];
    return true;
}
