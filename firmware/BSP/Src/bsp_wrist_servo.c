#include "bsp_wrist_servo.h"

#include "stm32f10x.h"

#define WRIST_SERVO_TIMER_PRESCALER 71u
#define WRIST_SERVO_TIMER_PERIOD_US 20000u

static int32_t current_angle_tenths = WRIST_SERVO_CENTER_ANGLE_TENTHS;

void bsp_wrist_servo_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef channel;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_TIM1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_8;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = WRIST_SERVO_TIMER_PRESCALER;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = WRIST_SERVO_TIMER_PERIOD_US - 1u;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM1, &timer);

    TIM_OCStructInit(&channel);
    channel.TIM_OCMode = TIM_OCMode_PWM1;
    channel.TIM_OutputState = TIM_OutputState_Enable;
    channel.TIM_Pulse = WRIST_SERVO_CENTER_PULSE_US;
    channel.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &channel);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

bool bsp_wrist_servo_set_angle_tenths(int32_t angle_tenths)
{
    if (angle_tenths < WRIST_SERVO_MIN_ANGLE_TENTHS ||
        angle_tenths > WRIST_SERVO_MAX_ANGLE_TENTHS) {
        return false;
    }
    current_angle_tenths = angle_tenths;
    TIM_SetCompare1(TIM1, bsp_wrist_servo_angle_to_pulse_us(angle_tenths));
    return true;
}

int32_t bsp_wrist_servo_angle_tenths(void)
{
    return current_angle_tenths;
}

uint16_t bsp_wrist_servo_pulse_us(void)
{
    return bsp_wrist_servo_angle_to_pulse_us(current_angle_tenths);
}
