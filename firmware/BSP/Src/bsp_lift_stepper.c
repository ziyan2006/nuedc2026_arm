#include "bsp_lift_stepper.h"

#include "stm32f10x.h"

#define LIFT_STEPPER_TIMER_PERIOD_US 1000u
#define LIFT_STEPPER_PULSE_WIDTH_US 20u
#define LIFT_STEPPER_UP_DIRECTION_HIGH 0u

void bsp_lift_stepper_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef channel;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_4;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_1);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);

#if LIFT_STEPPER_LIMITS_ENABLED
    GPIO_ResetBits(GPIOA, GPIO_Pin_5 | GPIO_Pin_6);
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_Init(GPIOA, &gpio);
#endif

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 71u;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = LIFT_STEPPER_TIMER_PERIOD_US - 1u;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &timer);

    TIM_OCStructInit(&channel);
    channel.TIM_OCMode = TIM_OCMode_PWM1;
    channel.TIM_OutputState = TIM_OutputState_Enable;
    channel.TIM_Pulse = 0u;
    channel.TIM_OCPolarity = TIM_OCPolarity_Low;
    TIM_OC1Init(TIM2, &channel);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}

bool bsp_lift_stepper_lower_limit_active(void)
{
#if LIFT_STEPPER_LIMITS_ENABLED
    return GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == Bit_RESET;
#else
    return false;
#endif
}

bool bsp_lift_stepper_upper_limit_active(void)
{
#if LIFT_STEPPER_LIMITS_ENABLED
    return GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_6) == Bit_RESET;
#else
    return false;
#endif
}

void bsp_lift_stepper_set_motion(bool enabled, bool upward, uint32_t pulse_rate_hz)
{
    uint32_t period_us;

    TIM_SetCompare1(TIM2, 0u);
    if (!enabled) {
        GPIO_SetBits(GPIOA, GPIO_Pin_4);
        return;
    }

    period_us = 1000000u / pulse_rate_hz;

    if ((upward && LIFT_STEPPER_UP_DIRECTION_HIGH) ||
        (!upward && !LIFT_STEPPER_UP_DIRECTION_HIGH)) {
        GPIO_SetBits(GPIOA, GPIO_Pin_1);
    }
    else {
        GPIO_ResetBits(GPIOA, GPIO_Pin_1);
    }
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
    TIM_SetAutoreload(TIM2, period_us - 1u);
    TIM_SetCompare1(TIM2, LIFT_STEPPER_PULSE_WIDTH_US);
}
