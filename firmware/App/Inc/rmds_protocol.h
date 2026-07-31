#ifndef RMDS_PROTOCOL_H
#define RMDS_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RMDS_FRAME_HEADER 0x3Eu
#define RMDS_MAX_FRAME_LENGTH 18u
#define RMDS_SPEED_SCALE 100u

typedef enum {
    RMDS_COMMAND_READ_PID = 0x30u,
    RMDS_COMMAND_WRITE_PID_RAM = 0x31u,
    RMDS_COMMAND_WRITE_PID_ROM = 0x32u,
    RMDS_COMMAND_READ_ACCELERATION = 0x33u,
    RMDS_COMMAND_MOTOR_OFF = 0x80u,
    RMDS_COMMAND_MOTOR_STOP = 0x81u,
    RMDS_COMMAND_MOTOR_RUN = 0x88u,
    RMDS_COMMAND_READ_MULTI_TURN_ANGLE = 0x92u,
    RMDS_COMMAND_READ_SINGLE_TURN_ANGLE = 0x94u,
    RMDS_COMMAND_READ_STATUS_1 = 0x9Au,
    RMDS_COMMAND_READ_STATUS_2 = 0x9Cu,
    RMDS_COMMAND_SPEED = 0xA2u,
    RMDS_COMMAND_MULTI_TURN_POSITION = 0xA4u,
    RMDS_COMMAND_SINGLE_TURN_POSITION = 0xA6u
} rmds_command_t;

size_t rmds_build_simple(uint8_t motor_id, rmds_command_t command,
                         uint8_t *frame, size_t capacity);
size_t rmds_build_speed(uint8_t motor_id, int32_t speed_centidps,
                        uint8_t *frame, size_t capacity);
size_t rmds_build_pid_write(uint8_t motor_id, rmds_command_t command,
                            uint8_t angle_kp, uint8_t angle_ki,
                            uint8_t speed_kp, uint8_t speed_ki,
                            uint8_t iq_kp, uint8_t iq_ki,
                            uint8_t *frame, size_t capacity);
size_t rmds_build_single_turn_position(uint8_t motor_id,
                                       uint16_t target_angle_centideg,
                                       uint32_t max_speed_centidps,
                                       uint8_t direction, uint8_t *frame,
                                       size_t capacity);
size_t rmds_build_multi_turn_position(uint8_t motor_id, int64_t angle_centideg,
                                      uint32_t max_speed_centidegps,
                                      uint8_t *frame, size_t capacity);
bool rmds_parse_multi_turn_angle(const uint8_t *frame, size_t length,
                                 uint8_t motor_id, int64_t *angle_centideg);
bool rmds_parse_single_turn_angle(const uint8_t *frame, size_t length,
                                  uint8_t motor_id, uint16_t *angle_centideg);
bool rmds_parse_status_1(const uint8_t *frame, size_t length,
                         uint8_t motor_id, int8_t *temperature_c,
                         uint16_t *bus_voltage_decivolts,
                         uint8_t *error_state);
bool rmds_parse_pid(const uint8_t *frame, size_t length, uint8_t motor_id,
                    uint8_t *angle_kp, uint8_t *angle_ki,
                    uint8_t *speed_kp, uint8_t *speed_ki,
                    uint8_t *iq_kp, uint8_t *iq_ki);
bool rmds_parse_acceleration(const uint8_t *frame, size_t length,
                             uint8_t motor_id, int32_t *acceleration_dps2);
bool rmds_parse_motion_status(const uint8_t *frame, size_t length,
                              uint8_t motor_id, rmds_command_t command,
                              int8_t *temperature_c, int16_t *output_power,
                              int16_t *speed_dps, uint16_t *encoder);

#endif
