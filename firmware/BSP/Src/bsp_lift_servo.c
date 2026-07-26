#include "bsp_lift_servo.h"

#include "stm32f10x.h"

#define LIFT_SERVO_MAX_PULSE_US 2500u

void bsp_lift_servo_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef channel;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 71u;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = 19999u;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &timer);

    TIM_OCStructInit(&channel);
    channel.TIM_OCMode = TIM_OCMode_PWM1;
    channel.TIM_OutputState = TIM_OutputState_Enable;
    channel.TIM_Pulse = 0u;
    channel.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM2, &channel);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}

void bsp_lift_servo_set_pulse_us(uint16_t pulse_us)
{
    if (pulse_us > LIFT_SERVO_MAX_PULSE_US) {
        pulse_us = LIFT_SERVO_MAX_PULSE_US;
    }
    TIM_SetCompare1(TIM2, pulse_us);
}
