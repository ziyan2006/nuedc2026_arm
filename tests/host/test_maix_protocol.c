#include <string.h>

#include "maix_protocol.h"
#include "test_common.h"

int main(void)
{
    char frame[160];
    maix_command_t command;

    ASSERT_EQ_INT(0x29B1,
                  maix_protocol_crc16((const uint8_t *)"123456789", 9u));
    ASSERT_TRUE(maix_protocol_format(frame, sizeof(frame), "ARM,42") > 0u);
    ASSERT_EQ_INT(MAIX_PARSE_OK, maix_protocol_parse(frame, &command));
    ASSERT_EQ_INT(MAIX_COMMAND_ARM, command.type);
    ASSERT_EQ_INT(42, command.sequence);

    ASSERT_TRUE(maix_protocol_format(
        frame, sizeof(frame), "TASK,7,35.0,40.0,210.0,150.0,-90.0") > 0u);
    ASSERT_EQ_INT(MAIX_PARSE_OK, maix_protocol_parse(frame, &command));
    ASSERT_EQ_INT(MAIX_COMMAND_TASK, command.type);
    ASSERT_EQ_INT(7, command.sequence);
    ASSERT_NEAR(35.0f, command.source_x_mm, 0.001f);
    ASSERT_NEAR(150.0f, command.target_y_mm, 0.001f);
    ASSERT_NEAR(-90.0f, command.rotation_deg, 0.001f);

    frame[6] = frame[6] == '7' ? '8' : '7';
    ASSERT_EQ_INT(MAIX_PARSE_CRC, maix_protocol_parse(frame, &command));
    ASSERT_EQ_INT(MAIX_PARSE_FORMAT,
                  maix_protocol_parse("TASK,1,2,3", &command));
    return 0;
}
