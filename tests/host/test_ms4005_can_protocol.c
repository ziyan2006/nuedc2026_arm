#include <stdint.h>

#include "ms4005_can_protocol.h"
#include "test_common.h"

int main(void)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];
    int64_t multi_turn_angle;
    int8_t temperature;
    int16_t voltage;
    int16_t current;
    uint8_t motor_state;
    uint8_t error_state;
    int16_t output_power;
    int16_t speed_dps;
    uint16_t encoder;
    const uint8_t multi_turn_response[] = {
        0x92u, 0xC7u, 0xCFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu
    };

    ASSERT_EQ_INT(0x141, ms4005_can_standard_id(1u));
    ASSERT_EQ_INT(0x160, ms4005_can_standard_id(32u));
    ASSERT_EQ_INT(0, ms4005_can_standard_id(0u));
    ASSERT_EQ_INT(0, ms4005_can_standard_id(33u));

    ASSERT_TRUE(ms4005_can_build_simple(MS4005_CAN_COMMAND_MOTOR_RUN,
                                        frame, sizeof(frame)));
    ASSERT_EQ_INT(0x88, frame[0]);
    ASSERT_EQ_INT(0x00, frame[1]);
    ASSERT_EQ_INT(0x00, frame[7]);

    ASSERT_TRUE(ms4005_can_build_multi_turn_position(120u, -18000,
                                                      frame, sizeof(frame)));
    ASSERT_EQ_INT(0xA4, frame[0]);
    ASSERT_EQ_INT(0x00, frame[1]);
    ASSERT_EQ_INT(0x78, frame[2]);
    ASSERT_EQ_INT(0x00, frame[3]);
    ASSERT_EQ_INT(0xB0, frame[4]);
    ASSERT_EQ_INT(0xB9, frame[5]);
    ASSERT_EQ_INT(0xFF, frame[6]);
    ASSERT_EQ_INT(0xFF, frame[7]);

    ASSERT_TRUE(ms4005_can_parse_multi_turn_angle(multi_turn_response,
                                                   sizeof(multi_turn_response),
                                                   &multi_turn_angle));
    ASSERT_TRUE(multi_turn_angle == -12345);
    ASSERT_TRUE(!ms4005_can_parse_multi_turn_angle(frame, sizeof(frame),
                                                    &multi_turn_angle));

    frame[0] = 0x9Au;
    frame[1] = 25u;
    frame[2] = 0x2Cu;
    frame[3] = 0x09u;
    frame[4] = 0x34u;
    frame[5] = 0x12u;
    frame[6] = 0x00u;
    frame[7] = 0x80u;
    ASSERT_TRUE(ms4005_can_parse_status_1(frame, sizeof(frame),
                                           &temperature, &voltage, &current,
                                           &motor_state, &error_state));
    ASSERT_EQ_INT(25, temperature);
    ASSERT_EQ_INT(2348, voltage);
    ASSERT_EQ_INT(0x1234, current);
    ASSERT_EQ_INT(0x00, motor_state);
    ASSERT_EQ_INT(0x80, error_state);

    frame[0] = 0xA4u;
    frame[1] = 25u;
    frame[2] = 0x2Cu;
    frame[3] = 0x00u;
    frame[4] = 0x78u;
    frame[5] = 0x00u;
    frame[6] = 0x34u;
    frame[7] = 0x12u;
    ASSERT_TRUE(ms4005_can_parse_status_2(
        frame, sizeof(frame), MS4005_CAN_COMMAND_MULTI_TURN_POSITION,
        &temperature, &output_power, &speed_dps, &encoder));
    ASSERT_EQ_INT(44, output_power);
    ASSERT_EQ_INT(120, speed_dps);
    ASSERT_EQ_INT(0x1234, encoder);
    return 0;
}
