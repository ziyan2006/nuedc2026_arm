#include "bsp_magnet.h"

#include "stm32f10x.h"

void bsp_magnet_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_5;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &gpio);
    bsp_magnet_set(false);
}

void bsp_magnet_set(bool enabled)
{
    if (enabled) {
        GPIO_SetBits(GPIOB, GPIO_Pin_5);
    }
    else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_5);
    }
}

bool bsp_magnet_is_enabled(void)
{
    return GPIO_ReadOutputDataBit(GPIOB, GPIO_Pin_5) == Bit_SET;
}
