#ifndef F32C_PROTOCOL_H
#define F32C_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define F32C_PARAMETER_READ_ADDRESS 0xFFu

typedef enum {
    F32C_FEEDBACK_SPEED = 0,
    F32C_FEEDBACK_TOTAL_ANGLE = 1,
    F32C_FEEDBACK_MECHANICAL_ANGLE = 2,
    F32C_FEEDBACK_ACCELERATION = 3,
    F32C_FEEDBACK_BUS_VOLTAGE = 4
} f32c_feedback_type_t;

typedef struct {
    uint8_t motor_id;
    f32c_feedback_type_t type;
    int32_t value;
} f32c_feedback_t;

typedef enum {
    F32C_PID_SPEED_KP = 0,
    F32C_PID_SPEED_KI,
    F32C_PID_POSITION_KP,
    F32C_PID_POSITION_KI
} f32c_pid_field_t;

typedef struct {
    uint8_t motor_id;
    uint8_t speed_kp;
    uint8_t speed_ki;
    uint8_t position_kp;
    uint8_t position_ki;
} f32c_parameters_t;

uint8_t f32c_bcc(const uint8_t *data, size_t length);
size_t f32c_build_enable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_disable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_mode(uint8_t motor_id, uint16_t mode, uint8_t *frame, size_t capacity);
size_t f32c_build_speed(uint8_t motor_id, int16_t rpm, uint8_t *frame, size_t capacity);
size_t f32c_build_position(uint8_t motor_id, int32_t angle_tenths,
                           uint8_t *frame, size_t capacity);
size_t f32c_build_feedback_request(uint8_t motor_id, f32c_feedback_type_t type,
                                   uint8_t *frame, size_t capacity);
size_t f32c_build_clear_turns(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_set_zero(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_parameters_request(uint8_t motor_id,
                                      uint8_t *frame, size_t capacity);
size_t f32c_build_pid(uint8_t motor_id, f32c_pid_field_t field, uint8_t value,
                      uint8_t *frame, size_t capacity);
size_t f32c_build_save_parameters(uint8_t motor_id,
                                  uint8_t *frame, size_t capacity);
bool f32c_parse_feedback(const uint8_t *frame, size_t length, f32c_feedback_t *feedback);
bool f32c_parse_feedback_at(const uint8_t *buffer, size_t length, size_t offset,
                            f32c_feedback_t *feedback);
f32c_feedback_type_t f32c_next_angle_feedback_type(
    f32c_feedback_type_t current_type);
bool f32c_parse_parameters(const uint8_t *frame, size_t length,
                           f32c_parameters_t *parameters);

#endif
