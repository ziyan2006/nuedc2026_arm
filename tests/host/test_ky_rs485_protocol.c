#include <stdint.h>
#include <string.h>

#include "ky_rs485_protocol.h"
#include "test_common.h"

static int assert_bytes(const uint8_t *expected, const uint8_t *actual, size_t length)
{
    ASSERT_TRUE(memcmp(expected, actual, length) == 0);
    return 0;
}

int main(void)
{
    uint8_t frame[KY_RS485_MAX_FRAME_LENGTH] = {0};
    const uint8_t enable_expected[] = {0x3Eu, 0x88u, 0x01u, 0x00u, 0xC7u};
    const uint8_t disable_expected[] = {0x3Eu, 0x80u, 0x01u, 0x00u, 0xBFu};
    const uint8_t angle_expected[] = {0x3Eu, 0x92u, 0x01u, 0x00u, 0xD1u};
    const uint8_t position_expected[] = {
        0x3Eu, 0xA4u, 0x01u, 0x0Cu, 0xEFu,
        0xD8u, 0xDCu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu,
        0x50u, 0x46u, 0x00u, 0x00u, 0x44u
    };
    const uint8_t angle_response[] = {
        0x3Eu, 0x92u, 0x01u, 0x08u, 0xD9u,
        0xD8u, 0xDCu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu,
        0xAEu
    };
    ky_rs485_frame_t parsed;
    int64_t angle = 0;

    ASSERT_EQ_INT(5, ky_rs485_build_enable(1u, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(enable_expected, frame, sizeof(enable_expected)));
    ASSERT_EQ_INT(5, ky_rs485_build_disable(1u, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(disable_expected, frame, sizeof(disable_expected)));
    ASSERT_EQ_INT(5, ky_rs485_build_read_multi_turn_angle(1u, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(angle_expected, frame, sizeof(angle_expected)));
    ASSERT_EQ_INT(18, ky_rs485_build_position(1u, -9000, 18000u, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(position_expected, frame, sizeof(position_expected)));

    ASSERT_TRUE(ky_rs485_parse_frame(angle_response, sizeof(angle_response), &parsed));
    ASSERT_EQ_INT(0x92, parsed.command);
    ASSERT_EQ_INT(1, parsed.motor_id);
    ASSERT_EQ_INT(8, parsed.data_length);
    ASSERT_TRUE(ky_rs485_parse_multi_turn_angle(angle_response, sizeof(angle_response), &angle));
    ASSERT_TRUE(angle == -9000);

    frame[0] = 0x00u;
    ASSERT_TRUE(!ky_rs485_parse_frame(frame, sizeof(angle_response), &parsed));
    ASSERT_EQ_INT(0, ky_rs485_build_position(1u, 0, 1u, frame, 17u));
    return 0;
}
