#ifndef LIFT_CONTROLLER_H
#define LIFT_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#define LIFT_SERVO_MIN_PULSE_US 500u
#define LIFT_SERVO_CENTER_PULSE_US 1500u
#define LIFT_SERVO_MAX_PULSE_US 2500u
#define LIFT_SERVO_TRAVEL_DEGREES 270u
#define LIFT_SERVO_WORK_MIN_ANGLE_TENTHS 2100u
#define LIFT_SERVO_WORK_MAX_ANGLE_TENTHS 2700u
#define LIFT_SERVO_WORK_MIN_PULSE_US 2056u
#define LIFT_SERVO_SLEW_US_PER_SECOND 300u
#define LIFT_SERVO_STEP_INTERVAL_MS 20u
#define LIFT_SERVO_UP_INCREASES_PULSE 1u

typedef enum {
    LIFT_MOTION_STOPPED = 0,
    LIFT_MOTION_UP,
    LIFT_MOTION_DOWN
} lift_motion_t;

typedef struct {
    uint16_t target_pulse_us;
    uint32_t last_update_ms;
    lift_motion_t motion;
    bool output_enabled;
} lift_controller_t;

void lift_controller_init(lift_controller_t *controller, uint32_t now_ms);
void lift_controller_start(lift_controller_t *controller, lift_motion_t motion,
                           uint32_t now_ms);
void lift_controller_stop(lift_controller_t *controller, uint32_t now_ms);
void lift_controller_restore_target_pulse(lift_controller_t *controller,
                                          uint16_t pulse_us, uint32_t now_ms);
void lift_controller_tick(lift_controller_t *controller, uint32_t now_ms);
uint16_t lift_controller_target_angle_tenths(const lift_controller_t *controller);

#endif
