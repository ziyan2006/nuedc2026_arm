#include <stdint.h>

#include "bsp_wrist_servo.h"
#include "test_common.h"

int main(void)
{
    ASSERT_EQ_INT(500, bsp_wrist_servo_angle_to_pulse_us(0));
    ASSERT_EQ_INT(1500, bsp_wrist_servo_angle_to_pulse_us(1350));
    ASSERT_EQ_INT(2500, bsp_wrist_servo_angle_to_pulse_us(2700));
    ASSERT_EQ_INT(1000, bsp_wrist_servo_angle_to_pulse_us(675));
    return 0;
}
