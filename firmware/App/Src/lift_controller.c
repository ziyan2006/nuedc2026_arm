#include "lift_controller.h"

static uint16_t clamp_pulse(uint32_t pulse_us)
{
    if (pulse_us < LIFT_SERVO_WORK_MIN_PULSE_US) {
        return LIFT_SERVO_WORK_MIN_PULSE_US;
    }
    if (pulse_us > LIFT_SERVO_MAX_PULSE_US) {
        return LIFT_SERVO_MAX_PULSE_US;
    }
    return (uint16_t)pulse_us;
}

void lift_controller_init(lift_controller_t *controller, uint32_t now_ms)
{
    controller->target_pulse_us = LIFT_SERVO_WORK_MIN_PULSE_US;
    controller->last_update_ms = now_ms;
    controller->motion = LIFT_MOTION_STOPPED;
    controller->output_enabled = false;
}

void lift_controller_start(lift_controller_t *controller, lift_motion_t motion,
                           uint32_t now_ms)
{
    if (motion != LIFT_MOTION_UP && motion != LIFT_MOTION_DOWN) {
        return;
    }
    controller->motion = motion;
    controller->last_update_ms = now_ms;
    controller->output_enabled = true;
}

void lift_controller_stop(lift_controller_t *controller, uint32_t now_ms)
{
    controller->motion = LIFT_MOTION_STOPPED;
    controller->last_update_ms = now_ms;
}

void lift_controller_restore_target_pulse(lift_controller_t *controller,
                                          uint16_t pulse_us, uint32_t now_ms)
{
    controller->target_pulse_us = clamp_pulse(pulse_us);
    controller->last_update_ms = now_ms;
    controller->motion = LIFT_MOTION_STOPPED;
    controller->output_enabled = false;
}

void lift_controller_tick(lift_controller_t *controller, uint32_t now_ms)
{
    uint32_t step_count;
    uint32_t pulse_delta;

    if (!controller->output_enabled || controller->motion == LIFT_MOTION_STOPPED) {
        controller->last_update_ms = now_ms;
        return;
    }

    step_count = (uint32_t)(now_ms - controller->last_update_ms) /
                 LIFT_SERVO_STEP_INTERVAL_MS;
    if (step_count == 0u) {
        return;
    }
    controller->last_update_ms += step_count * LIFT_SERVO_STEP_INTERVAL_MS;
    pulse_delta = step_count *
                  (LIFT_SERVO_SLEW_US_PER_SECOND * LIFT_SERVO_STEP_INTERVAL_MS / 1000u);

    if ((controller->motion == LIFT_MOTION_UP && LIFT_SERVO_UP_INCREASES_PULSE) ||
        (controller->motion == LIFT_MOTION_DOWN && !LIFT_SERVO_UP_INCREASES_PULSE)) {
        controller->target_pulse_us = clamp_pulse((uint32_t)controller->target_pulse_us +
                                                  pulse_delta);
        if (controller->target_pulse_us == LIFT_SERVO_MAX_PULSE_US) {
            controller->motion = LIFT_MOTION_STOPPED;
        }
    }
    else {
        controller->target_pulse_us = clamp_pulse(
            pulse_delta > controller->target_pulse_us ? 0u :
            (uint32_t)controller->target_pulse_us - pulse_delta);
        if (controller->target_pulse_us == LIFT_SERVO_WORK_MIN_PULSE_US) {
            controller->motion = LIFT_MOTION_STOPPED;
        }
    }
}

uint16_t lift_controller_target_angle_tenths(const lift_controller_t *controller)
{
    const uint32_t offset_us = controller->target_pulse_us - LIFT_SERVO_MIN_PULSE_US;
    const uint32_t travel_us = LIFT_SERVO_MAX_PULSE_US - LIFT_SERVO_MIN_PULSE_US;
    const uint16_t angle_tenths =
        (uint16_t)((offset_us * LIFT_SERVO_TRAVEL_DEGREES * 10u + travel_us / 2u) /
                   travel_us);

    if (controller->target_pulse_us <= LIFT_SERVO_WORK_MIN_PULSE_US) {
        return LIFT_SERVO_WORK_MIN_ANGLE_TENTHS;
    }
    if (angle_tenths < LIFT_SERVO_WORK_MIN_ANGLE_TENTHS) {
        return LIFT_SERVO_WORK_MIN_ANGLE_TENTHS;
    }
    if (angle_tenths > LIFT_SERVO_WORK_MAX_ANGLE_TENTHS) {
        return LIFT_SERVO_WORK_MAX_ANGLE_TENTHS;
    }
    return angle_tenths;
}
