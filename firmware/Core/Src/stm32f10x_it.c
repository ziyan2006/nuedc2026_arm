#include "stm32f10x_it.h"

#include "bsp_serial.h"
#include "bsp_vision_uart.h"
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
    bsp_vision_uart_irq();
}
