#include <stdint.h>

#include "rmds_protocol.h"
#include "test_common.h"

int main(void)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];
    int64_t multi_turn_angle;
    uint16_t single_turn_angle;
    int8_t temperature_c;
    uint16_t bus_voltage_decivolts;
    uint8_t error_state;
    uint8_t angle_kp;
    uint8_t angle_ki;
    uint8_t speed_kp;
    uint8_t speed_ki;
    uint8_t iq_kp;
    uint8_t iq_ki;
    int32_t acceleration_dps2;
    int8_t motion_temperature_c;
    int16_t output_power;
    int16_t speed_dps;
    uint16_t encoder;
    const uint8_t multi_turn_response[] = {
        0x3Eu, 0x92u, 0x01u, 0x08u, 0xD9u,
        0xC7u, 0xCFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu,
        0x90u
    };
    const uint8_t single_turn_response[] = {
        0x3Eu, 0x94u, 0x01u, 0x02u, 0xD5u, 0x34u, 0x12u, 0x46u
    };
    const uint8_t status_response[] = {
        0x3Eu, 0x9Au, 0x01u, 0x07u, 0xE0u,
        0x1Fu, 0x00u, 0x78u, 0x00u, 0x00u, 0x00u, 0x04u, 0x9Bu
    };
    const uint8_t pid_response[] = {
        0x3Eu, 0x30u, 0x01u, 0x06u, 0x75u,
        10u, 0u, 20u, 1u, 30u, 2u, 0x3Fu
    };
    const uint8_t acceleration_response[] = {
        0x3Eu, 0x33u, 0x01u, 0x04u, 0x76u,
        0xE8u, 0x03u, 0x00u, 0x00u, 0xEBu
    };
    const uint8_t status_2_response[] = {
        0x3Eu, 0x9Cu, 0x01u, 0x07u, 0xE2u,
        0x1Fu, 0x88u, 0xFFu, 0x03u, 0x00u, 0x34u, 0x12u, 0xEFu
    };

    ASSERT_EQ_INT(5, rmds_build_simple(1u, RMDS_COMMAND_MOTOR_RUN,
                                        frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0x88, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x00, frame[3]);
    ASSERT_EQ_INT(0xC7, frame[4]);

    ASSERT_EQ_INT(10, rmds_build_speed(1u, 500, frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0xA2, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x04, frame[3]);
    ASSERT_EQ_INT(0xE5, frame[4]);
    ASSERT_EQ_INT(0xF4, frame[5]);
    ASSERT_EQ_INT(0x01, frame[6]);
    ASSERT_EQ_INT(0x00, frame[7]);
    ASSERT_EQ_INT(0x00, frame[8]);
    ASSERT_EQ_INT(0xF5, frame[9]);

    ASSERT_EQ_INT(14, rmds_build_single_turn_position(
        1u, 9000u, 1000u, 0u, frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0xA6, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x08, frame[3]);
    ASSERT_EQ_INT(0xED, frame[4]);
    ASSERT_EQ_INT(0x00, frame[5]);
    ASSERT_EQ_INT(0x28, frame[6]);
    ASSERT_EQ_INT(0x23, frame[7]);
    ASSERT_EQ_INT(0x00, frame[8]);
    ASSERT_EQ_INT(0xE8, frame[9]);
    ASSERT_EQ_INT(0x03, frame[10]);
    ASSERT_EQ_INT(0x00, frame[11]);
    ASSERT_EQ_INT(0x00, frame[12]);
    ASSERT_EQ_INT(0x36, frame[13]);
    ASSERT_EQ_INT(0, rmds_build_single_turn_position(
        1u, 0u, 0u, 2u, frame, sizeof(frame)));

    ASSERT_EQ_INT(12, rmds_build_pid_write(
        1u, RMDS_COMMAND_WRITE_PID_RAM, 100u, 0u, 40u, 20u, 0u, 0u,
        frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0x31, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x06, frame[3]);
    ASSERT_EQ_INT(0x76, frame[4]);
    ASSERT_EQ_INT(100, frame[5]);
    ASSERT_EQ_INT(0, frame[6]);
    ASSERT_EQ_INT(40, frame[7]);
    ASSERT_EQ_INT(20, frame[8]);
    ASSERT_EQ_INT(0, frame[9]);
    ASSERT_EQ_INT(0, frame[10]);
    ASSERT_EQ_INT(160, frame[11]);

    ASSERT_EQ_INT(12, rmds_build_pid_write(
        1u, RMDS_COMMAND_WRITE_PID_ROM, 40u, 0u, 20u, 5u, 0u, 0u,
        frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0x32, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x06, frame[3]);
    ASSERT_EQ_INT(0x77, frame[4]);
    ASSERT_EQ_INT(40, frame[5]);
    ASSERT_EQ_INT(0, frame[6]);
    ASSERT_EQ_INT(20, frame[7]);
    ASSERT_EQ_INT(5, frame[8]);
    ASSERT_EQ_INT(0, frame[9]);
    ASSERT_EQ_INT(0, frame[10]);
    ASSERT_EQ_INT(65, frame[11]);

    ASSERT_EQ_INT(RMDS_MAX_FRAME_LENGTH,
                  rmds_build_multi_turn_position(1u, -12345, 3000u,
                                                   frame, sizeof(frame)));
    ASSERT_EQ_INT(0x3E, frame[0]);
    ASSERT_EQ_INT(0xA4, frame[1]);
    ASSERT_EQ_INT(0x01, frame[2]);
    ASSERT_EQ_INT(0x0C, frame[3]);
    ASSERT_EQ_INT(0xEF, frame[4]);
    ASSERT_EQ_INT(0xC7, frame[5]);
    ASSERT_EQ_INT(0xCF, frame[6]);
    ASSERT_EQ_INT(0xFF, frame[7]);
    ASSERT_EQ_INT(0xFF, frame[12]);
    ASSERT_EQ_INT(0xB8, frame[13]);
    ASSERT_EQ_INT(0x0B, frame[14]);
    ASSERT_EQ_INT(0x00, frame[15]);
    ASSERT_EQ_INT(0x00, frame[16]);
    ASSERT_EQ_INT(0x53, frame[17]);

    ASSERT_TRUE(rmds_parse_multi_turn_angle(multi_turn_response,
                                             sizeof(multi_turn_response), 1u,
                                             &multi_turn_angle));
    ASSERT_TRUE(multi_turn_angle == -12345);
    ASSERT_TRUE(rmds_parse_single_turn_angle(single_turn_response,
                                              sizeof(single_turn_response), 1u,
                                              &single_turn_angle));
    ASSERT_EQ_INT(0x1234, single_turn_angle);
    ASSERT_TRUE(!rmds_parse_single_turn_angle(single_turn_response,
                                               sizeof(single_turn_response), 2u,
                                               &single_turn_angle));
    ASSERT_TRUE(rmds_parse_status_1(status_response, sizeof(status_response),
                                    1u, &temperature_c,
                                    &bus_voltage_decivolts, &error_state));
    ASSERT_EQ_INT(31, temperature_c);
    ASSERT_EQ_INT(120, bus_voltage_decivolts);
    ASSERT_EQ_INT(4, error_state);
    ASSERT_TRUE(rmds_parse_pid(pid_response, sizeof(pid_response), 1u,
                               &angle_kp, &angle_ki, &speed_kp, &speed_ki,
                               &iq_kp, &iq_ki));
    ASSERT_EQ_INT(10, angle_kp);
    ASSERT_EQ_INT(0, angle_ki);
    ASSERT_EQ_INT(20, speed_kp);
    ASSERT_EQ_INT(1, speed_ki);
    ASSERT_EQ_INT(30, iq_kp);
    ASSERT_EQ_INT(2, iq_ki);
    ASSERT_TRUE(rmds_parse_acceleration(acceleration_response,
                                        sizeof(acceleration_response), 1u,
                                        &acceleration_dps2));
    ASSERT_EQ_INT(1000, acceleration_dps2);
    ASSERT_TRUE(rmds_parse_motion_status(status_2_response,
                                         sizeof(status_2_response), 1u,
                                         RMDS_COMMAND_READ_STATUS_2,
                                         &motion_temperature_c,
                                         &output_power, &speed_dps, &encoder));
    ASSERT_EQ_INT(31, motion_temperature_c);
    ASSERT_EQ_INT(-120, output_power);
    ASSERT_EQ_INT(3, speed_dps);
    ASSERT_EQ_INT(0x1234, encoder);
    return 0;
}
