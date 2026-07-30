#ifndef BSP_LIFT_STEPPER_H
#define BSP_LIFT_STEPPER_H

#include <stdbool.h>
#include <stdint.h>

#define LIFT_STEPPER_LIMITS_ENABLED 0u

void bsp_lift_stepper_init(void);
bool bsp_lift_stepper_lower_limit_active(void);
bool bsp_lift_stepper_upper_limit_active(void);
void bsp_lift_stepper_set_motion(bool enabled, bool upward, uint32_t pulse_rate_hz);

#endif
