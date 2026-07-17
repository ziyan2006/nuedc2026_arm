#ifndef F32C_PROTOCOL_H
#define F32C_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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
bool f32c_parse_feedback(const uint8_t *frame, size_t length, f32c_feedback_t *feedback);

#endif
