#ifndef BSP_WRIST_SERVO_H
#define BSP_WRIST_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define WRIST_SERVO_MIN_ANGLE_TENTHS 0
#define WRIST_SERVO_MAX_ANGLE_TENTHS 2700
#define WRIST_SERVO_CENTER_ANGLE_TENTHS 1350
#define WRIST_SERVO_MIN_PULSE_US 500u
#define WRIST_SERVO_CENTER_PULSE_US 1500u
#define WRIST_SERVO_MAX_PULSE_US 2500u

static inline uint16_t bsp_wrist_servo_angle_to_pulse_us(int32_t angle_tenths)
{
    return (uint16_t)(WRIST_SERVO_MIN_PULSE_US +
        ((uint32_t)angle_tenths *
         (WRIST_SERVO_MAX_PULSE_US - WRIST_SERVO_MIN_PULSE_US)) /
        (uint32_t)WRIST_SERVO_MAX_ANGLE_TENTHS);
}

void bsp_wrist_servo_init(void);
bool bsp_wrist_servo_set_angle_tenths(int32_t angle_tenths);
int32_t bsp_wrist_servo_angle_tenths(void);
uint16_t bsp_wrist_servo_pulse_us(void);

#endif
