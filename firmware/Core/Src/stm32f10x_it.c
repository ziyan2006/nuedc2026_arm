#include "stm32f10x_it.h"

#include "bsp_serial.h"
#include "bsp_time.h"

void SysTick_Handler(void)
{
    bsp_time_systick_irq();
}

void USART1_IRQHandler(void)
{
    bsp_serial_usart1_irq();
}

void USART2_IRQHandler(void)
{
    bsp_serial_usart2_irq();
}

void USART3_IRQHandler(void)
{
    bsp_serial_usart3_irq();
}

void EXTI9_5_IRQHandler(void)
{
    bsp_serial_exti9_5_irq();
}

void TIM3_IRQHandler(void)
{
    bsp_serial_tim3_irq();
}

void TIM4_IRQHandler(void)
{
    bsp_serial_tim4_irq();
}
