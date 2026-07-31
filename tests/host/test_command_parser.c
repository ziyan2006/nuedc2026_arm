#include <string.h>

#include "command_parser.h"
#include "test_common.h"

int main(void)
{
    arm_command_t command;
    char oversized[120];

    ASSERT_TRUE(command_parse("GOTO 200 80", &command));
    ASSERT_EQ_INT(ARM_COMMAND_GOTO, command.type);
    ASSERT_NEAR(200.0f, command.x_mm, 0.001f);
    ASSERT_NEAR(80.0f, command.y_mm, 0.001f);

    ASSERT_TRUE(command_parse("  status  ", &command));
    ASSERT_EQ_INT(ARM_COMMAND_STATUS, command.type);
    ASSERT_TRUE(command_parse("ZERO PREPARE", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_PREPARE, command.type);
    ASSERT_TRUE(command_parse("zero   confirm", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_CONFIRM, command.type);
    ASSERT_TRUE(command_parse("ZERO TEMPORARY", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_TEMPORARY, command.type);
    ASSERT_TRUE(command_parse("zero save", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_SAVE, command.type);
    ASSERT_TRUE(command_parse("enable", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ENABLE, command.type);
    ASSERT_TRUE(command_parse("DISABLE", &command));
    ASSERT_EQ_INT(ARM_COMMAND_DISABLE, command.type);
    ASSERT_TRUE(command_parse("STOP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_STOP, command.type);
    ASSERT_TRUE(command_parse("HELP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_HELP, command.type);
    ASSERT_TRUE(command_parse("PID GET SHOULDER", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PID_GET, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_JOINT_SHOULDER, command.joint);
    ASSERT_TRUE(command_parse("pid get elbow", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PID_GET, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_JOINT_ELBOW, command.joint);
    ASSERT_TRUE(command_parse("PID SET SHOULDER SPEED KP 12", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PID_SET, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_JOINT_SHOULDER, command.joint);
    ASSERT_EQ_INT(ARM_COMMAND_PID_SPEED_KP, command.pid_field);
    ASSERT_EQ_INT(12, command.pid_value);
    ASSERT_TRUE(command_parse("PID SET ELBOW POSITION KI 7", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PID_SET, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_JOINT_ELBOW, command.joint);
    ASSERT_EQ_INT(ARM_COMMAND_PID_POSITION_KI, command.pid_field);
    ASSERT_EQ_INT(7, command.pid_value);
    ASSERT_TRUE(command_parse("PID SAVE SHOULDER CONFIRM", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PID_SAVE, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_JOINT_SHOULDER, command.joint);
    ASSERT_TRUE(command_parse("LIFT UP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_UP, command.type);
    ASSERT_TRUE(command_parse("lift down", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_DOWN, command.type);
    ASSERT_TRUE(command_parse("LIFT STOP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_STOP, command.type);
    ASSERT_TRUE(command_parse("lift home", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_HOME, command.type);
    ASSERT_TRUE(command_parse("LIFT STATUS", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_STATUS, command.type);
    ASSERT_TRUE(command_parse("LIFT REFERENCE TOP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_REFERENCE_TOP, command.type);
    ASSERT_TRUE(command_parse("LIFT GO TOP", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_GO_TOP, command.type);
    ASSERT_TRUE(command_parse("lift go bottom", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_GO_BOTTOM, command.type);
    ASSERT_TRUE(command_parse("LIFT HEIGHT 42.5", &command));
    ASSERT_EQ_INT(ARM_COMMAND_LIFT_HEIGHT, command.type);
    ASSERT_NEAR(42.5f, command.lift_height_mm, 0.001f);
    ASSERT_TRUE(command_parse("MAGNET ON", &command));
    ASSERT_EQ_INT(ARM_COMMAND_MAGNET_ON, command.type);
    ASSERT_TRUE(command_parse("magnet off", &command));
    ASSERT_EQ_INT(ARM_COMMAND_MAGNET_OFF, command.type);
    ASSERT_TRUE(command_parse("MAGNET STATUS", &command));
    ASSERT_EQ_INT(ARM_COMMAND_MAGNET_STATUS, command.type);
    ASSERT_TRUE(command_parse("WRIST ANGLE 135.5", &command));
    ASSERT_EQ_INT(ARM_COMMAND_WRIST_ANGLE, command.type);
    ASSERT_NEAR(135.5f, command.wrist_angle_deg, 0.001f);
    ASSERT_TRUE(command_parse("wrist center", &command));
    ASSERT_EQ_INT(ARM_COMMAND_WRIST_CENTER, command.type);
    ASSERT_TRUE(command_parse("WRIST STATUS", &command));
    ASSERT_EQ_INT(ARM_COMMAND_WRIST_STATUS, command.type);
    ASSERT_TRUE(command_parse("PAPER CALIBRATION START", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CALIBRATION_START, command.type);
    ASSERT_TRUE(command_parse("PAPER CAPTURE RT", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CAPTURE, command.type);
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CORNER_RT, command.paper_corner);
    ASSERT_TRUE(command_parse("PAPER CALIBRATION STATUS", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CALIBRATION_STATUS, command.type);
    ASSERT_TRUE(command_parse("PAPER CALIBRATION SAVE", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CALIBRATION_SAVE, command.type);
    ASSERT_TRUE(command_parse("PAPER CALIBRATION CLEAR", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_CALIBRATION_CLEAR, command.type);
    ASSERT_TRUE(command_parse("PAPER GOTO 148.5 105", &command));
    ASSERT_EQ_INT(ARM_COMMAND_PAPER_GOTO, command.type);
    ASSERT_NEAR(148.5f, command.x_mm, 0.001f);

    ASSERT_TRUE(!command_parse("GOTO 10", &command));
    ASSERT_TRUE(!command_parse("GOTO nan 20", &command));
    ASSERT_TRUE(!command_parse("GOTO 10 20 EXTRA", &command));
    ASSERT_TRUE(!command_parse("UNKNOWN", &command));
    ASSERT_TRUE(!command_parse("PID SET SHOULDER SPEED KP 256", &command));
    ASSERT_TRUE(!command_parse("PID SET SHOULDER SPEED KD 1", &command));
    ASSERT_TRUE(!command_parse("PID SAVE SHOULDER", &command));
    ASSERT_TRUE(!command_parse("PID GET WRIST", &command));
    ASSERT_TRUE(!command_parse("LIFT", &command));
    ASSERT_TRUE(!command_parse("LIFT REFERENCE BOTTOM", &command));
    ASSERT_TRUE(!command_parse("LIFT GO MIDDLE", &command));
    ASSERT_TRUE(!command_parse("LIFT HEIGHT nan", &command));
    ASSERT_TRUE(!command_parse("LIFT SIDEWAYS", &command));
    ASSERT_TRUE(!command_parse("MAGNET", &command));
    ASSERT_TRUE(!command_parse("MAGNET TOGGLE", &command));
    ASSERT_TRUE(!command_parse("WRIST ANGLE -1", &command));
    ASSERT_TRUE(!command_parse("WRIST ANGLE 270.1", &command));
    ASSERT_TRUE(!command_parse("WRIST ANGLE nan", &command));
    ASSERT_TRUE(!command_parse("WRIST CENTER EXTRA", &command));
    ASSERT_TRUE(!command_parse("PAPER CAPTURE CENTER", &command));
    ASSERT_TRUE(!command_parse("PAPER GOTO 300 20 EXTRA", &command));
    ASSERT_TRUE(!command_parse("", &command));
    ASSERT_TRUE(!command_parse(NULL, &command));
    ASSERT_TRUE(!command_parse("STATUS", NULL));

    memset(oversized, 'A', sizeof(oversized));
    oversized[sizeof(oversized) - 1u] = '\0';
    ASSERT_TRUE(!command_parse(oversized, &command));
    return 0;
}
