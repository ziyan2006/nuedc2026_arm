#include "lift_controller.h"

static uint32_t ramp_steps(void)
{
    return ((LIFT_STEPPER_START_RATE_HZ + LIFT_STEPPER_CRUISE_RATE_HZ) *
            LIFT_STEPPER_RAMP_TIME_MS) / 2000u;
}

static void update_limits(lift_controller_t *controller, bool lower_limit_active,
                          bool upper_limit_active)
{
    if (!controller->limits_enabled) {
        controller->lower_limit_active = false;
        controller->upper_limit_active = false;
        return;
    }
    controller->lower_limit_active = lower_limit_active;
    controller->upper_limit_active = upper_limit_active;
    if (lower_limit_active) {
        controller->homed = true;
        controller->reference_valid = true;
        controller->position_steps = 0u;
        controller->target_steps = 0u;
        controller->endpoint = LIFT_ENDPOINT_BOTTOM;
    }
    else if (upper_limit_active) {
        controller->reference_valid = true;
        controller->position_steps = LIFT_STEPPER_TRAVEL_STEPS;
        controller->target_steps = LIFT_STEPPER_TRAVEL_STEPS;
        controller->endpoint = LIFT_ENDPOINT_TOP;
    }
}

static uint32_t target_remaining_steps(const lift_controller_t *controller)
{
    if (controller->target_steps >= controller->position_steps) {
        return controller->target_steps - controller->position_steps;
    }
    return controller->position_steps - controller->target_steps;
}

static bool target_transition_allowed(const lift_controller_t *controller,
                                      uint32_t target_steps)
{
    return (controller->endpoint == LIFT_ENDPOINT_TOP &&
            target_steps == LIFT_STEPPER_SAFE_BOTTOM_STEPS) ||
           (controller->endpoint == LIFT_ENDPOINT_BOTTOM &&
            target_steps == LIFT_STEPPER_TRAVEL_STEPS);
}

static lift_endpoint_t endpoint_for_target(uint32_t target_steps)
{
    return target_steps == LIFT_STEPPER_TRAVEL_STEPS ?
        LIFT_ENDPOINT_TOP : LIFT_ENDPOINT_BOTTOM;
}

static uint32_t target_rate_hz(const lift_controller_t *controller, uint32_t now_ms)
{
    uint32_t acceleration_rate;
    uint32_t deceleration_rate;
    uint32_t elapsed_ms = now_ms - controller->motion_started_ms;
    uint32_t remaining_steps = target_remaining_steps(controller);
    uint32_t ramp_distance = ramp_steps();

    if (elapsed_ms >= LIFT_STEPPER_RAMP_TIME_MS) {
        acceleration_rate = LIFT_STEPPER_CRUISE_RATE_HZ;
    }
    else {
        acceleration_rate = LIFT_STEPPER_START_RATE_HZ +
            ((LIFT_STEPPER_CRUISE_RATE_HZ - LIFT_STEPPER_START_RATE_HZ) * elapsed_ms) /
            LIFT_STEPPER_RAMP_TIME_MS;
    }
    if (remaining_steps >= ramp_distance) {
        deceleration_rate = LIFT_STEPPER_CRUISE_RATE_HZ;
    }
    else {
        deceleration_rate = LIFT_STEPPER_START_RATE_HZ +
            ((LIFT_STEPPER_CRUISE_RATE_HZ - LIFT_STEPPER_START_RATE_HZ) * remaining_steps) /
            ramp_distance;
    }
    return acceleration_rate < deceleration_rate ? acceleration_rate : deceleration_rate;
}

void lift_controller_init(lift_controller_t *controller, uint32_t now_ms,
                          bool limits_enabled)
{
    controller->position_steps = 0u;
    controller->target_steps = 0u;
    controller->last_update_ms = now_ms;
    controller->motion_started_ms = now_ms;
    controller->pulse_rate_hz = 0u;
    controller->step_remainder = 0u;
    controller->motion = LIFT_MOTION_STOPPED;
    controller->endpoint = LIFT_ENDPOINT_UNKNOWN;
    controller->output_enabled = false;
    controller->target_active = false;
    controller->limits_enabled = limits_enabled;
    controller->reference_valid = false;
    controller->homed = false;
    controller->lower_limit_active = false;
    controller->upper_limit_active = false;
}

void lift_controller_set_top_reference(lift_controller_t *controller, uint32_t now_ms)
{
    lift_controller_stop(controller, now_ms);
    controller->position_steps = LIFT_STEPPER_TRAVEL_STEPS;
    controller->target_steps = LIFT_STEPPER_TRAVEL_STEPS;
    controller->reference_valid = true;
    controller->endpoint = LIFT_ENDPOINT_TOP;
}

lift_start_result_t lift_controller_start(lift_controller_t *controller,
                                          lift_motion_t motion,
                                          bool lower_limit_active,
                                          bool upper_limit_active,
                                          uint32_t now_ms)
{
    update_limits(controller, lower_limit_active, upper_limit_active);
    controller->last_update_ms = now_ms;
    controller->motion_started_ms = now_ms;
    controller->step_remainder = 0u;

    if ((controller->limits_enabled && lower_limit_active && upper_limit_active) ||
        (motion != LIFT_MOTION_UP && motion != LIFT_MOTION_DOWN)) {
        lift_controller_stop(controller, now_ms);
        return LIFT_START_LIMIT_FAULT;
    }
    if (controller->limits_enabled && motion == LIFT_MOTION_UP && !controller->homed) {
        return LIFT_START_NOT_HOMED;
    }
    if (controller->limits_enabled &&
        ((motion == LIFT_MOTION_UP && upper_limit_active) ||
         (motion == LIFT_MOTION_DOWN && lower_limit_active))) {
        lift_controller_stop(controller, now_ms);
        return LIFT_START_LIMIT_ACTIVE;
    }

    controller->motion = motion;
    controller->output_enabled = true;
    controller->target_active = false;
    controller->pulse_rate_hz = LIFT_STEPPER_START_RATE_HZ;
    return LIFT_START_OK;
}

lift_target_result_t lift_controller_start_target(lift_controller_t *controller,
                                                   uint32_t target_steps,
                                                   uint32_t now_ms)
{
    if (!controller->reference_valid) {
        return LIFT_TARGET_NOT_REFERENCED;
    }
    if (controller->output_enabled) {
        return LIFT_TARGET_BUSY;
    }
    if (target_steps > LIFT_STEPPER_TRAVEL_STEPS) {
        return LIFT_TARGET_OUT_OF_RANGE;
    }
    if (!target_transition_allowed(controller, target_steps)) {
        return LIFT_TARGET_INVALID_TRANSITION;
    }

    controller->target_steps = target_steps;
    controller->last_update_ms = now_ms;
    controller->motion_started_ms = now_ms;
    controller->step_remainder = 0u;
    controller->target_active = true;
    if (target_steps == controller->position_steps) {
        lift_controller_stop(controller, now_ms);
        return LIFT_TARGET_OK;
    }
    controller->motion = target_steps > controller->position_steps ?
        LIFT_MOTION_UP : LIFT_MOTION_DOWN;
    controller->endpoint = LIFT_ENDPOINT_UNKNOWN;
    controller->output_enabled = true;
    controller->pulse_rate_hz = LIFT_STEPPER_START_RATE_HZ;
    return LIFT_TARGET_OK;
}

void lift_controller_stop(lift_controller_t *controller, uint32_t now_ms)
{
    controller->motion = LIFT_MOTION_STOPPED;
    controller->output_enabled = false;
    controller->target_active = false;
    controller->pulse_rate_hz = 0u;
    controller->step_remainder = 0u;
    controller->last_update_ms = now_ms;
}

void lift_controller_abort(lift_controller_t *controller, uint32_t now_ms)
{
    lift_controller_stop(controller, now_ms);
    controller->reference_valid = false;
    controller->endpoint = LIFT_ENDPOINT_UNKNOWN;
}

void lift_controller_tick(lift_controller_t *controller, uint32_t now_ms,
                          bool lower_limit_active, bool upper_limit_active)
{
    uint32_t elapsed_ms;
    uint32_t step_delta;
    uint32_t step_numerator;

    update_limits(controller, lower_limit_active, upper_limit_active);
    if (controller->limits_enabled && lower_limit_active && upper_limit_active) {
        lift_controller_stop(controller, now_ms);
        return;
    }
    if (controller->limits_enabled && controller->motion == LIFT_MOTION_DOWN &&
        lower_limit_active) {
        lift_controller_stop(controller, now_ms);
        return;
    }
    if (controller->limits_enabled && controller->motion == LIFT_MOTION_UP &&
        upper_limit_active) {
        lift_controller_stop(controller, now_ms);
        return;
    }
    if (!controller->output_enabled || controller->motion == LIFT_MOTION_STOPPED) {
        controller->last_update_ms = now_ms;
        return;
    }

    elapsed_ms = (uint32_t)(now_ms - controller->last_update_ms);
    if (controller->target_active) {
        controller->pulse_rate_hz = target_rate_hz(controller, now_ms);
    }
    else {
        controller->pulse_rate_hz = LIFT_STEPPER_START_RATE_HZ;
    }
    step_numerator = elapsed_ms * controller->pulse_rate_hz + controller->step_remainder;
    step_delta = step_numerator / 1000u;
    controller->step_remainder = step_numerator % 1000u;
    if (step_delta == 0u) {
        return;
    }
    controller->last_update_ms = now_ms;

    if (controller->motion == LIFT_MOTION_UP) {
        if ((controller->target_active &&
             step_delta >= controller->target_steps - controller->position_steps) ||
            (controller->reference_valid &&
             step_delta >= LIFT_STEPPER_TRAVEL_STEPS - controller->position_steps)) {
            controller->position_steps = controller->target_active ? controller->target_steps :
                LIFT_STEPPER_TRAVEL_STEPS;
            if (controller->target_active) {
                controller->endpoint = endpoint_for_target(controller->target_steps);
            }
            lift_controller_stop(controller, now_ms);
        }
        else {
            controller->position_steps += step_delta;
        }
    }
    else if (controller->reference_valid) {
        if (step_delta >= controller->position_steps ||
            (controller->target_active &&
             step_delta >= controller->position_steps - controller->target_steps)) {
            controller->position_steps = controller->target_active ? controller->target_steps : 0u;
            if (controller->target_active) {
                controller->endpoint = endpoint_for_target(controller->target_steps);
            }
            lift_controller_stop(controller, now_ms);
        }
        else {
            controller->position_steps -= step_delta;
        }
    }
    else {
        controller->position_steps += step_delta;
    }
}
