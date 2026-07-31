#include <stdbool.h>
#include <stdint.h>

#include "arm_controller.h"
#include "gravity_compensation.h"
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
                   arm_controller_goto(&controller, 0.0f, -200.0f, 16u));

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 122.69f, 122.69f, 20u));
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    ASSERT_EQ_INT(2, shoulder.position_count);
    ASSERT_EQ_INT(2, elbow.position_count);
    ASSERT_EQ_INT(ARM_RESULT_BUSY,
                  arm_controller_goto(&controller, 200.0f, 0.0f, 30u));

    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 40u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 40u);
    arm_controller_tick(&controller, 40u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_MOTION_COMPLETION_EXACT,
                  arm_controller_motion_completion(&controller));
    arm_controller_current_point(&controller, &point);
    ASSERT_NEAR(122.69f, point.x_mm, 0.05f);
    ASSERT_NEAR(122.69f, point.y_mm, 0.05f);

    ASSERT_EQ_INT(ARM_RESULT_OK,
                  arm_controller_goto(&controller, 122.69f, 122.69f, 100u));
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
                  arm_controller_goto(&controller, 122.69f, 122.69f, 700u));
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
                  arm_controller_goto(&controller, 122.69f, 122.69f, 2000u));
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
    ASSERT_EQ_INT(0, shoulder.zero_count);
    ASSERT_EQ_INT(0, elbow.zero_count);
    ASSERT_EQ_INT(0, shoulder.clear_turns_count);
    ASSERT_EQ_INT(0, elbow.clear_turns_count);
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

    {
        arm_controller_t correction_controller;
        fake_motor_t correction_shoulder = {0};
        fake_motor_t correction_elbow = {0};
        int32_t initial_command;

        arm_controller_init(&correction_controller,
                            make_port(&correction_shoulder),
                            make_port(&correction_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_enable(&correction_controller, 0u));
        arm_controller_on_angle(&correction_controller,
                                ARM_JOINT_SHOULDER, 0.0f, 10u);
        arm_controller_on_angle(&correction_controller,
                                ARM_JOINT_ELBOW, 0.0f, 10u);
        arm_controller_tick(&correction_controller, 10u);
        ASSERT_EQ_INT(ARM_STATE_READY,
                      arm_controller_state(&correction_controller));
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_goto(&correction_controller,
                                           200.0f, 80.0f, 20u));
        initial_command = correction_shoulder.last_position_tenths;
        arm_controller_on_angle(&correction_controller,
                                 ARM_JOINT_SHOULDER, 30.0f, 120u);
        arm_controller_on_angle(&correction_controller,
                                ARM_JOINT_ELBOW, -90.0f, 120u);
        arm_controller_tick(&correction_controller, 120u);
        ASSERT_EQ_INT(2, correction_shoulder.position_count);
        ASSERT_EQ_INT(initial_command, correction_shoulder.last_position_tenths);

        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_SHOULDER,
            (float)initial_command / 10.0f - 2.0f, 220u);
        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_ELBOW,
            (float)correction_elbow.last_position_tenths / 10.0f, 220u);
        arm_controller_tick(&correction_controller, 220u);
        ASSERT_EQ_INT(2, correction_shoulder.position_count);

        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_SHOULDER,
            (float)initial_command / 10.0f - 2.0f, 320u);
        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_ELBOW,
            (float)correction_elbow.last_position_tenths / 10.0f, 320u);
        arm_controller_tick(&correction_controller, 320u);
        ASSERT_EQ_INT(2, correction_shoulder.position_count);

        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_SHOULDER,
            (float)initial_command / 10.0f - 2.0f, 340u);
        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_ELBOW,
            (float)correction_elbow.last_position_tenths / 10.0f, 340u);
        arm_controller_tick(&correction_controller, 340u);
        ASSERT_EQ_INT(2, correction_shoulder.position_count);
        ASSERT_EQ_INT(initial_command, correction_shoulder.last_position_tenths);

        arm_controller_tick(&correction_controller, 350u);
        ASSERT_EQ_INT(2, correction_shoulder.position_count);

        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_SHOULDER,
            (float)initial_command / 10.0f, 420u);
        arm_controller_on_angle(
            &correction_controller, ARM_JOINT_ELBOW,
            (float)correction_elbow.last_position_tenths / 10.0f, 420u);
        arm_controller_tick(&correction_controller, 420u);
        ASSERT_EQ_INT(ARM_STATE_READY,
                      arm_controller_state(&correction_controller));
        ASSERT_EQ_INT(2, correction_shoulder.position_count);
        ASSERT_EQ_INT(initial_command, correction_shoulder.last_position_tenths);
    }
    {
        arm_controller_t hold_controller;
        fake_motor_t hold_shoulder = {0};
        fake_motor_t hold_elbow = {0};
        int position_count_after_reached;

        arm_controller_init(&hold_controller,
                            make_port(&hold_shoulder),
                            make_port(&hold_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_enable(&hold_controller, 0u));
        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_SHOULDER, 0.0f, 10u);
        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_ELBOW, 90.0f, 10u);
        arm_controller_tick(&hold_controller, 10u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_goto(&hold_controller,
                                           122.69f, 122.69f, 20u));
        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_SHOULDER, 0.0f, 120u);
        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_ELBOW, 90.0f, 120u);
        arm_controller_tick(&hold_controller, 120u);
        ASSERT_EQ_INT(ARM_STATE_READY,
                      arm_controller_state(&hold_controller));
        position_count_after_reached = hold_shoulder.position_count;

        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_SHOULDER, -4.0f, 220u);
        arm_controller_on_angle(&hold_controller,
                                ARM_JOINT_ELBOW, 90.0f, 220u);
        arm_controller_tick(&hold_controller, 220u);
        ASSERT_EQ_INT(ARM_STATE_READY,
                      arm_controller_state(&hold_controller));
        ASSERT_EQ_INT(position_count_after_reached,
                      hold_shoulder.position_count);
        ASSERT_EQ_INT(0, hold_shoulder.last_position_tenths);
    }
    {
        arm_controller_t enable_hold_controller;
        fake_motor_t enable_hold_shoulder = {0};
        fake_motor_t enable_hold_elbow = {0};

        arm_controller_init(&enable_hold_controller,
                            make_port(&enable_hold_shoulder),
                            make_port(&enable_hold_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_enable(&enable_hold_controller, 0u));
        arm_controller_on_angle(&enable_hold_controller,
                                ARM_JOINT_SHOULDER, 12.3f, 10u);
        arm_controller_on_angle(&enable_hold_controller,
                                ARM_JOINT_ELBOW, -45.6f, 10u);
        arm_controller_tick(&enable_hold_controller, 10u);
        ASSERT_EQ_INT(ARM_STATE_READY,
                      arm_controller_state(&enable_hold_controller));
        ASSERT_EQ_INT(1, enable_hold_shoulder.position_count);
        ASSERT_EQ_INT(1, enable_hold_elbow.position_count);
        ASSERT_EQ_INT(123, enable_hold_shoulder.last_position_tenths);
        ASSERT_EQ_INT(-456, enable_hold_elbow.last_position_tenths);
    }
    {
        arm_controller_t exact_controller;
        fake_motor_t exact_shoulder = {0};
        fake_motor_t exact_elbow = {0};

        arm_controller_init(&exact_controller, make_port(&exact_shoulder),
                            make_port(&exact_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_enable(&exact_controller, 0u));
        arm_controller_on_angle(&exact_controller, ARM_JOINT_SHOULDER, 20.0f, 10u);
        arm_controller_on_angle(&exact_controller, ARM_JOINT_ELBOW, 30.0f, 10u);
        arm_controller_tick(&exact_controller, 10u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_goto_angles(&exact_controller,
                                                 45.0f, -90.0f, 20u));
        ASSERT_EQ_INT(450, exact_shoulder.last_position_tenths);
        ASSERT_EQ_INT(-900, exact_elbow.last_position_tenths);
        ASSERT_EQ_INT(ARM_RESULT_BUSY,
                      arm_controller_goto_angles(&exact_controller,
                                                 30.0f, 40.0f, 21u));
    }
    {
        arm_controller_t limit_controller;
        fake_motor_t limit_shoulder = {0};
        fake_motor_t limit_elbow = {0};

        arm_controller_init(&limit_controller, make_port(&limit_shoulder),
                            make_port(&limit_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_enable(&limit_controller, 0u));
        arm_controller_on_angle(&limit_controller,
                                ARM_JOINT_SHOULDER, 186.0f, 10u);
        arm_controller_on_angle(&limit_controller,
                                ARM_JOINT_ELBOW, 0.0f, 10u);
        arm_controller_tick(&limit_controller, 10u);
        ASSERT_EQ_INT(ARM_STATE_FAULT,
                      arm_controller_state(&limit_controller));
        ASSERT_EQ_INT(ARM_RESULT_JOINT_LIMIT,
                      arm_controller_fault(&limit_controller));
        ASSERT_TRUE(limit_shoulder.disable_count > 0);
        ASSERT_TRUE(limit_elbow.disable_count > 0);
    }
    {
        arm_controller_t gravity_controller;
        fake_motor_t gravity_shoulder = {0};
        fake_motor_t gravity_elbow = {0};
        const arm_gravity_compensation_t *gravity;

        arm_controller_init(&gravity_controller, make_port(&gravity_shoulder),
                            make_port(&gravity_elbow), 0u);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_gravity_configure(&gravity_controller,
                                                       2.0f, 0.0f, 4.0f,
                                                       10.0f, -1));
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_gravity_set_enabled(&gravity_controller,
                                                         true, 0u));
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_enable(&gravity_controller, 0u));
        ASSERT_EQ_INT(ARM_RESULT_INVALID_STATE,
                      arm_controller_gravity_configure(&gravity_controller,
                                                       1.0f, 0.0f, 4.0f,
                                                       10.0f, -1));
        arm_controller_on_angle(&gravity_controller,
                                ARM_JOINT_SHOULDER, 10.0f, 10u);
        arm_controller_on_angle(&gravity_controller,
                                ARM_JOINT_ELBOW, 90.0f, 10u);
        arm_controller_tick(&gravity_controller, 10u);
        ASSERT_EQ_INT(100, gravity_shoulder.last_position_tenths);

        {
            const int position_count_before_feedback = gravity_shoulder.position_count;

            arm_controller_tick(&gravity_controller, 110u);
            ASSERT_EQ_INT(position_count_before_feedback,
                          gravity_shoulder.position_count);
        }

        arm_controller_tick(&gravity_controller, 130u);
        gravity = arm_controller_gravity(&gravity_controller);
        ASSERT_TRUE(gravity != NULL);
        ASSERT_NEAR(-1.3f, gravity->applied_bias_deg, 0.01f);
        ASSERT_EQ_INT(87, gravity_shoulder.last_position_tenths);
        ASSERT_NEAR(10.0f, gravity_controller.target_deg[ARM_JOINT_SHOULDER],
                    0.001f);

        arm_forward(20.0f, 90.0f, &point);
        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_goto(&gravity_controller, point.x_mm,
                                          point.y_mm, 120u));
        ASSERT_EQ_INT(187, gravity_shoulder.last_position_tenths);
        ASSERT_NEAR(20.0f, gravity_controller.target_deg[ARM_JOINT_SHOULDER],
                    0.05f);

        ASSERT_EQ_INT(ARM_RESULT_OK,
                      arm_controller_disable(&gravity_controller));
        ASSERT_NEAR(0.0f, arm_controller_gravity(&gravity_controller)->applied_bias_deg,
                    0.001f);
    }
    return 0;
}
