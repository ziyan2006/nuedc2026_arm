#ifndef KY_RS485_PROTOCOL_H
#define KY_RS485_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define KY_RS485_MAX_FRAME_LENGTH 18u

typedef struct {
    uint8_t command;
    uint8_t motor_id;
    const uint8_t *data;
    size_t data_length;
} ky_rs485_frame_t;

size_t ky_rs485_build_enable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t ky_rs485_build_disable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t ky_rs485_build_stop(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t ky_rs485_build_set_zero(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t ky_rs485_build_read_multi_turn_angle(uint8_t motor_id, uint8_t *frame,
                                             size_t capacity);
size_t ky_rs485_build_position(uint8_t motor_id, int64_t target_centideg,
                               uint32_t max_speed_centideg_per_second,
                               uint8_t *frame, size_t capacity);
bool ky_rs485_parse_frame(const uint8_t *frame, size_t length,
                          ky_rs485_frame_t *parsed);
bool ky_rs485_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                     int64_t *angle_centideg);

#endif
