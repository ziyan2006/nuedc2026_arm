#include "lift_controller.h"
#include "test_common.h"

int main(void)
{
    lift_controller_t controller;

    ASSERT_EQ_INT(13600, LIFT_STEPPER_SAFE_BOTTOM_STEPS);

    lift_controller_init(&controller, 100u, false);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_TRUE(!controller.output_enabled);
    ASSERT_TRUE(!controller.homed);
    ASSERT_EQ_INT(0, controller.position_steps);
    ASSERT_EQ_INT(LIFT_ENDPOINT_UNKNOWN, controller.endpoint);

    ASSERT_EQ_INT(LIFT_TARGET_NOT_REFERENCED,
                  lift_controller_start_target(&controller, 0u, 100u));

    lift_controller_set_top_reference(&controller, 101u);
    ASSERT_TRUE(controller.reference_valid);
    ASSERT_EQ_INT(LIFT_STEPPER_TRAVEL_STEPS, controller.position_steps);
    ASSERT_EQ_INT(LIFT_ENDPOINT_TOP, controller.endpoint);

    ASSERT_EQ_INT(LIFT_TARGET_INVALID_TRANSITION,
                  lift_controller_start_target(&controller,
                                               LIFT_STEPPER_TRAVEL_STEPS, 102u));

    ASSERT_EQ_INT(LIFT_TARGET_OK,
                  lift_controller_start_target(&controller,
                                               LIFT_STEPPER_SAFE_BOTTOM_STEPS, 102u));
    ASSERT_EQ_INT(LIFT_MOTION_DOWN, controller.motion);
    ASSERT_TRUE(controller.output_enabled);
    ASSERT_EQ_INT(LIFT_STEPPER_START_RATE_HZ, controller.pulse_rate_hz);

    lift_controller_tick(&controller, 852u, false, false);
    ASSERT_EQ_INT(LIFT_STEPPER_CRUISE_RATE_HZ, controller.pulse_rate_hz);

    for (uint32_t now_ms = 853u; now_ms < 10000u; ++now_ms) {
        lift_controller_tick(&controller, now_ms, false, false);
    }
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_TRUE(!controller.output_enabled);
    ASSERT_TRUE(controller.reference_valid);
    ASSERT_EQ_INT(LIFT_STEPPER_SAFE_BOTTOM_STEPS, controller.position_steps);
    ASSERT_EQ_INT(LIFT_ENDPOINT_BOTTOM, controller.endpoint);

    ASSERT_EQ_INT(LIFT_TARGET_INVALID_TRANSITION,
                  lift_controller_start_target(&controller,
                                               LIFT_STEPPER_SAFE_BOTTOM_STEPS, 10001u));

    ASSERT_EQ_INT(LIFT_TARGET_OK,
                  lift_controller_start_target(&controller,
                                               LIFT_STEPPER_TRAVEL_STEPS, 10001u));
    for (uint32_t now_ms = 10002u; now_ms < 20000u; ++now_ms) {
        lift_controller_tick(&controller, now_ms, false, false);
    }
    ASSERT_EQ_INT(LIFT_STEPPER_TRAVEL_STEPS, controller.position_steps);
    ASSERT_EQ_INT(LIFT_MOTION_STOPPED, controller.motion);
    ASSERT_EQ_INT(LIFT_ENDPOINT_TOP, controller.endpoint);

    lift_controller_abort(&controller, 20001u);
    ASSERT_TRUE(!controller.reference_valid);
    ASSERT_EQ_INT(LIFT_ENDPOINT_UNKNOWN, controller.endpoint);
    return 0;
}
