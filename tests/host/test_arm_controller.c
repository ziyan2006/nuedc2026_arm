#include <stdbool.h>
#include <stdint.h>

#include "arm_controller.h"
#include "test_common.h"

typedef struct {
    int enable_count;
    int disable_count;
    int mode_count;
    int speed_count;
    int position_count;
    int request_count;
    int zero_count;
    int clear_turns_count;
    int32_t last_position_tenths;
} fake_motor_t;

static bool fake_enable(void *context)
{
    ((fake_motor_t *)context)->enable_count++;
    return true;
}

static bool fake_disable(void *context)
{
    ((fake_motor_t *)context)->disable_count++;
    return true;
}

static bool fake_mode(void *context)
{
    ((fake_motor_t *)context)->mode_count++;
    return true;
}

static bool fake_speed(void *context, int16_t rpm)
{
    ((fake_motor_t *)context)->speed_count++;
    return rpm == 5;
}

static bool fake_position(void *context, int32_t value)
{
    fake_motor_t *motor = (fake_motor_t *)context;
    motor->position_count++;
    motor->last_position_tenths = value;
    return true;
}

static bool fake_request(void *context)
{
    ((fake_motor_t *)context)->request_count++;
    return true;
}

static bool fake_zero(void *context)
{
    ((fake_motor_t *)context)->zero_count++;
    return true;
}

static bool fake_clear(void *context)
{
    ((fake_motor_t *)context)->clear_turns_count++;
    return true;
}

static arm_motor_port_t make_port(fake_motor_t *motor)
{
    arm_motor_port_t port = {
        motor, fake_enable, fake_disable, fake_mode, fake_speed,
        fake_position, fake_request, fake_zero, fake_clear
    };
    return port;
}

int main(void)
{
    arm_controller_t controller;
    fake_motor_t shoulder = {0};
    fake_motor_t elbow = {0};
    arm_point_t point;

    arm_controller_init(&controller, make_port(&shoulder), make_port(&elbow), 0u);
    ASSERT_EQ_INT(ARM_STATE_DISABLED, arm_controller_state(&controller));
    ASSERT_TRUE(arm_controller_pid_tuning_allowed(&controller));
    ASSERT_EQ_INT(ARM_RESULT_NOT_ENABLED,
                  arm_controller_goto(&controller, 200.0f, 80.0f, 0u));

    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_enable(&controller, 0u));
    ASSERT_TRUE(!arm_controller_pid_tuning_allowed(&controller));
    ASSERT_EQ_INT(1, shoulder.enable_count);
    ASSERT_EQ_INT(1, elbow.enable_count);
    ASSERT_EQ_INT(1, shoulder.mode_count);
    ASSERT_EQ_INT(1, elbow.mode_count);
    ASSERT_EQ_INT(1, shoulder.speed_count);
    ASSERT_EQ_INT(1, elbow.speed_count);

    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 10u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 0.0f, 10u);
    arm_controller_tick(&controller, 10u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));
    ASSERT_TRUE(!arm_controller_pid_tuning_allowed(&controller));

    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 11u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 0.0f, 11u);
    arm_controller_tick(&controller, 10u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));

    ASSERT_EQ_INT(ARM_RESULT_UNREACHABLE,
                  arm_controller_goto(&controller, 400.0f, 0.0f, 15u));
    ASSERT_EQ_INT(ARM_RESULT_JOINT_LIMIT,
                  arm_controller_goto(&controller, 0.0f, -250.0f, 16u));

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 151.94f, 151.94f, 20u));
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    ASSERT_EQ_INT(1, shoulder.position_count);
    ASSERT_EQ_INT(1, elbow.position_count);
    ASSERT_EQ_INT(ARM_RESULT_BUSY,
                  arm_controller_goto(&controller, 200.0f, 0.0f, 30u));

    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 40u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 40u);
    arm_controller_tick(&controller, 40u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_MOTION_COMPLETION_EXACT,
                  arm_controller_motion_completion(&controller));
    arm_controller_current_point(&controller, &point);
    ASSERT_NEAR(151.94f, point.x_mm, 0.05f);
    ASSERT_NEAR(151.94f, point.y_mm, 0.05f);

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 151.94f, 151.94f, 100u));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 100u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 100u);
    arm_controller_tick(&controller, 100u);
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 599u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 599u);
    arm_controller_tick(&controller, 599u);
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 600u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 600u);
    arm_controller_tick(&controller, 600u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_MOTION_COMPLETION_SETTLED_WITH_ERROR,
                  arm_controller_motion_completion(&controller));
    ASSERT_EQ_INT(0, shoulder.disable_count);
    ASSERT_EQ_INT(0, elbow.disable_count);

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 151.94f, 151.94f, 700u));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 700u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 700u);
    arm_controller_tick(&controller, 700u);
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 3.1f, 1000u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 1000u);
    arm_controller_tick(&controller, 1000u);
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 1100u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 1100u);
    arm_controller_tick(&controller, 1100u);
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 1599u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 1599u);
    arm_controller_tick(&controller, 1599u);
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 2.9f, 1600u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 1600u);
    arm_controller_tick(&controller, 1600u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 151.94f, 151.94f, 2000u));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 5.0f, 12001u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 12001u);
    arm_controller_tick(&controller, 12001u);
    ASSERT_EQ_INT(ARM_STATE_FAULT, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_RESULT_MOTION_TIMEOUT, arm_controller_fault(&controller));
    ASSERT_TRUE(shoulder.disable_count > 0);
    ASSERT_TRUE(elbow.disable_count > 0);

    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_disable(&controller));
    ASSERT_EQ_INT(ARM_STATE_DISABLED, arm_controller_state(&controller));
    shoulder.enable_count = 0;
    elbow.enable_count = 0;
    shoulder.mode_count = 0;
    elbow.mode_count = 0;
    shoulder.speed_count = 0;
    elbow.speed_count = 0;
    shoulder.request_count = 0;
    elbow.request_count = 0;

    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_zero_prepare(&controller, 13000u));
    ASSERT_EQ_INT(ARM_STATE_ZERO_PENDING, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_zero_confirm(&controller, 13010u));
    ASSERT_EQ_INT(ARM_STATE_DISABLED, arm_controller_state(&controller));
    ASSERT_EQ_INT(1, shoulder.zero_count);
    ASSERT_EQ_INT(1, elbow.zero_count);
    ASSERT_EQ_INT(1, shoulder.clear_turns_count);
    ASSERT_EQ_INT(1, elbow.clear_turns_count);
    ASSERT_EQ_INT(0, shoulder.enable_count);
    ASSERT_EQ_INT(0, elbow.enable_count);
    ASSERT_EQ_INT(0, shoulder.mode_count);
    ASSERT_EQ_INT(0, elbow.mode_count);
    ASSERT_EQ_INT(0, shoulder.speed_count);
    ASSERT_EQ_INT(0, elbow.speed_count);
    ASSERT_EQ_INT(0, shoulder.request_count);
    ASSERT_EQ_INT(0, elbow.request_count);
    arm_controller_tick(&controller, 13010u);
    ASSERT_EQ_INT(1, shoulder.request_count);
    ASSERT_EQ_INT(1, elbow.request_count);
    arm_controller_tick(&controller, 14000u);
    ASSERT_EQ_INT(ARM_STATE_DISABLED, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_fault(&controller));
    return 0;
}
