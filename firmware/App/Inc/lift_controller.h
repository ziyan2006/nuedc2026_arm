#ifndef LIFT_CONTROLLER_H
#define LIFT_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#define LIFT_STEPPER_TRAVEL_STEPS 40000u
#define LIFT_STEPPER_SAFE_BOTTOM_STEPS 13600u
#define LIFT_STEPPER_START_RATE_HZ 1000u
#define LIFT_STEPPER_CRUISE_RATE_HZ 8000u
#define LIFT_STEPPER_RAMP_TIME_MS 750u

typedef enum {
    LIFT_MOTION_STOPPED = 0,
    LIFT_MOTION_UP,
    LIFT_MOTION_DOWN
} lift_motion_t;

typedef enum {
    LIFT_ENDPOINT_UNKNOWN = 0,
    LIFT_ENDPOINT_TOP,
    LIFT_ENDPOINT_BOTTOM
} lift_endpoint_t;

typedef enum {
    LIFT_START_OK = 0,
    LIFT_START_NOT_HOMED,
    LIFT_START_LIMIT_ACTIVE,
    LIFT_START_LIMIT_FAULT
} lift_start_result_t;

typedef enum {
    LIFT_TARGET_OK = 0,
    LIFT_TARGET_NOT_REFERENCED,
    LIFT_TARGET_BUSY,
    LIFT_TARGET_INVALID_TRANSITION,
    LIFT_TARGET_OUT_OF_RANGE
} lift_target_result_t;

typedef struct {
    uint32_t position_steps;
    uint32_t target_steps;
    uint32_t last_update_ms;
    uint32_t motion_started_ms;
    uint32_t pulse_rate_hz;
    uint32_t step_remainder;
    lift_motion_t motion;
    lift_endpoint_t endpoint;
    bool output_enabled;
    bool target_active;
    bool limits_enabled;
    bool reference_valid;
    bool homed;
    bool lower_limit_active;
    bool upper_limit_active;
} lift_controller_t;

void lift_controller_init(lift_controller_t *controller, uint32_t now_ms,
                          bool limits_enabled);
void lift_controller_set_top_reference(lift_controller_t *controller, uint32_t now_ms);
lift_start_result_t lift_controller_start(lift_controller_t *controller,
                                          lift_motion_t motion,
                                          bool lower_limit_active,
                                          bool upper_limit_active,
                                          uint32_t now_ms);
lift_target_result_t lift_controller_start_target(lift_controller_t *controller,
                                                   uint32_t target_steps,
                                                   uint32_t now_ms);
void lift_controller_stop(lift_controller_t *controller, uint32_t now_ms);
void lift_controller_abort(lift_controller_t *controller, uint32_t now_ms);
void lift_controller_tick(lift_controller_t *controller, uint32_t now_ms,
                          bool lower_limit_active, bool upper_limit_active);

#endif
