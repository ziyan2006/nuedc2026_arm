#include "lift_controller.h"
#include "test_common.h"

int main(void)
{
    lift_controller_t controller;

    lift_controller_init(&controller, 100u);
    ASSERT_EQ_INT(LIFT_SERVO_WORK_MIN_PULSE_US, controller.target_pulse_us);
    ASSERT_EQ_INT(2056, LIFT_SERVO_WORK_MIN_PULSE_US);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_TRUE(!controller.output_enabled);
    ASSERT_EQ_INT(2100, lift_controller_target_angle_tenths(&controller));

    lift_controller_restore_target_pulse(&controller, 500u, 101u);
    ASSERT_EQ_INT(LIFT_SERVO_WORK_MIN_PULSE_US, controller.target_pulse_us);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_TRUE(!controller.output_enabled);

    lift_controller_restore_target_pulse(&controller, 2100u, 102u);
    ASSERT_EQ_INT(2100, controller.target_pulse_us);
    ASSERT_EQ_INT(2160, lift_controller_target_angle_tenths(&controller));
    ASSERT_TRUE(!controller.output_enabled);

    lift_controller_restore_target_pulse(&controller,
                                         LIFT_SERVO_WORK_MIN_PULSE_US, 103u);

    lift_controller_start(&controller, LIFT_MOTION_UP, 103u);
    ASSERT_TRUE(controller.output_enabled);
    ASSERT_EQ_INT(LIFT_MOTION_UP, controller.motion);
    lift_controller_tick(&controller, 1103u);
    ASSERT_EQ_INT(2356, controller.target_pulse_us);
    ASSERT_EQ_INT(2506, lift_controller_target_angle_tenths(&controller));

    lift_controller_stop(&controller, 1103u);
    lift_controller_tick(&controller, 2103u);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_EQ_INT(2356, controller.target_pulse_us);
    ASSERT_TRUE(controller.output_enabled);

    lift_controller_start(&controller, LIFT_MOTION_DOWN, 2103u);
    lift_controller_tick(&controller, 12103u);
    ASSERT_EQ_INT(LIFT_SERVO_WORK_MIN_PULSE_US, controller.target_pulse_us);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_EQ_INT(2100, lift_controller_target_angle_tenths(&controller));

    lift_controller_start(&controller, LIFT_MOTION_UP, 12103u);
    lift_controller_tick(&controller, 22103u);
    ASSERT_EQ_INT(LIFT_SERVO_MAX_PULSE_US, controller.target_pulse_us);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_EQ_INT(2700, lift_controller_target_angle_tenths(&controller));
    return 0;
}
