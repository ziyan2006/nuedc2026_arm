#ifndef BSP_LIFT_SERVO_H
#define BSP_LIFT_SERVO_H

#include <stdint.h>

void bsp_lift_servo_init(void);
void bsp_lift_servo_set_pulse_us(uint16_t pulse_us);

#endif
