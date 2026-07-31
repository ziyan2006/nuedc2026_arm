#include <stdint.h>
#include <string.h>

#include "f32c_protocol.h"
#include "test_common.h"

static int assert_bytes(const uint8_t *expected, const uint8_t *actual, size_t length)
{
    ASSERT_TRUE(memcmp(expected, actual, length) == 0);
    return 0;
}

int main(void)
{
    uint8_t frame[24] = {0};
    const uint8_t enable_expected[] = {0x7A, 0x01, 0x06, 0x7D, 0x7B};
    const uint8_t mode_expected[] = {0x7A, 0x01, 0x00, 0x00, 0x01, 0x7A, 0x7B};
    const uint8_t speed_expected[] = {0x7A, 0x02, 0x01, 0x00, 0x05, 0x7C, 0x7B};
    const uint8_t feedback_expected[] = {0x7A, 0x01, 0x0E, 0x01, 0x74, 0x7B};
    const uint8_t position_expected[] = {
        0x7A, 0x02, 0x02, 0xFF, 0xFF, 0xFC, 0x18, 0x9E, 0x7B
    };
    const uint8_t parameters_request_expected[] = {0x7A, 0xFF, 0x0C, 0x89, 0x7B};
    const uint8_t speed_kp_expected[] = {0x7A, 0x02, 0x0F, 0x00, 0x15, 0x62, 0x7B};
    const uint8_t speed_ki_zero_expected[] = {0x7A, 0x02, 0x10, 0x00, 0x00, 0x68, 0x7B};
    const uint8_t speed_ki_max_expected[] = {0x7A, 0x02, 0x10, 0x01, 0x00, 0x69, 0x7B};
    const uint8_t save_expected[] = {0x7A, 0x02, 0x08, 0x70, 0x7B};
    uint8_t response[] = {0x7A, 0x02, 0x01, 0x00, 0x00, 0x04, 0xD2, 0xAF, 0x7B};
    const uint8_t combined_feedback[] = {
        0x7A, 0x02, 0x01, 0x00, 0x00, 0x04, 0xD2, 0xAF, 0x7B,
        0x7A, 0x02, 0x02, 0x00, 0x00, 0x01, 0xC2, 0xB9, 0x7B
    };
    uint8_t parameters_response[20] = {
        0x7A, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 10, 9, 50, 5, 0x00, 0x7B
    };
    f32c_feedback_t feedback;
    f32c_parameters_t parameters;

    ASSERT_EQ_INT(5, f32c_build_enable(1, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(enable_expected, frame, sizeof(enable_expected)));
    ASSERT_EQ_INT(7, f32c_build_mode(1, 1, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(mode_expected, frame, sizeof(mode_expected)));
    ASSERT_EQ_INT(7, f32c_build_speed(2, 5, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(speed_expected, frame, sizeof(speed_expected)));
    ASSERT_EQ_INT(6, f32c_build_feedback_request(
        1, F32C_FEEDBACK_TOTAL_ANGLE, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(feedback_expected, frame, sizeof(feedback_expected)));
    ASSERT_EQ_INT(9, f32c_build_position(2, -1000, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(position_expected, frame, sizeof(position_expected)));
    ASSERT_EQ_INT(5, f32c_build_parameters_request(F32C_PARAMETER_READ_ADDRESS,
                                                    frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(parameters_request_expected, frame,
                                  sizeof(parameters_request_expected)));
    ASSERT_EQ_INT(7, f32c_build_pid(2, F32C_PID_SPEED_KP, 20, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(speed_kp_expected, frame, sizeof(speed_kp_expected)));
    ASSERT_EQ_INT(7, f32c_build_pid(2, F32C_PID_SPEED_KI, 0, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(speed_ki_zero_expected, frame,
                                   sizeof(speed_ki_zero_expected)));
    ASSERT_EQ_INT(7, f32c_build_pid(2, F32C_PID_SPEED_KI, 255, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(speed_ki_max_expected, frame,
                                   sizeof(speed_ki_max_expected)));
    ASSERT_EQ_INT(5, f32c_build_save_parameters(2, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(save_expected, frame, sizeof(save_expected)));

    ASSERT_TRUE(f32c_parse_feedback(response, sizeof(response), &feedback));
    ASSERT_EQ_INT(2, feedback.motor_id);
    ASSERT_EQ_INT(F32C_FEEDBACK_TOTAL_ANGLE, feedback.type);
    ASSERT_EQ_INT(1234, feedback.value);
    ASSERT_TRUE(f32c_parse_feedback_at(combined_feedback, sizeof(combined_feedback),
                                       0u, &feedback));
    ASSERT_EQ_INT(F32C_FEEDBACK_TOTAL_ANGLE, feedback.type);
    ASSERT_EQ_INT(1234, feedback.value);
    ASSERT_TRUE(f32c_parse_feedback_at(combined_feedback, sizeof(combined_feedback),
                                       9u, &feedback));
    ASSERT_EQ_INT(F32C_FEEDBACK_MECHANICAL_ANGLE, feedback.type);
    ASSERT_EQ_INT(450, feedback.value);
    ASSERT_TRUE(!f32c_parse_feedback_at(combined_feedback, sizeof(combined_feedback),
                                        10u, &feedback));
    ASSERT_EQ_INT(F32C_FEEDBACK_MECHANICAL_ANGLE,
                  f32c_next_angle_feedback_type(F32C_FEEDBACK_TOTAL_ANGLE));
    ASSERT_EQ_INT(F32C_FEEDBACK_TOTAL_ANGLE,
                  f32c_next_angle_feedback_type(F32C_FEEDBACK_MECHANICAL_ANGLE));
    ASSERT_EQ_INT(F32C_FEEDBACK_TOTAL_ANGLE,
                  f32c_next_angle_feedback_type(F32C_FEEDBACK_SPEED));

    parameters_response[18] = f32c_bcc(parameters_response, 18u);
    ASSERT_TRUE(f32c_parse_parameters(parameters_response,
                                      sizeof(parameters_response), &parameters));
    ASSERT_EQ_INT(2, parameters.motor_id);
    ASSERT_EQ_INT(10, parameters.speed_kp);
    ASSERT_EQ_INT(9, parameters.speed_ki);
    ASSERT_EQ_INT(50, parameters.position_kp);
    ASSERT_EQ_INT(5, parameters.position_ki);

    response[7] ^= 0x01;
    ASSERT_TRUE(!f32c_parse_feedback(response, sizeof(response), &feedback));
    parameters_response[18] ^= 0x01;
    ASSERT_TRUE(!f32c_parse_parameters(parameters_response,
                                       sizeof(parameters_response), &parameters));
    ASSERT_EQ_INT(0, f32c_build_enable(1, frame, 4));
    ASSERT_EQ_INT(0, f32c_build_pid(2, (f32c_pid_field_t)99, 20,
                                    frame, sizeof(frame)));
    ASSERT_TRUE(!f32c_parse_feedback(NULL, 0, &feedback));
    ASSERT_TRUE(!f32c_parse_parameters(NULL, 0, &parameters));
    return 0;
}
