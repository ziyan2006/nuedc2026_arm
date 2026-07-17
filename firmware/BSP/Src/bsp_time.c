#include "bsp_time.h"

#include "stm32f10x.h"

static volatile uint32_t millisecond_count;

void bsp_time_init(void)
{
    millisecond_count = 0u;
    (void)SysTick_Config(SystemCoreClock / 1000u);
}

uint32_t bsp_time_now_ms(void)
{
    return millisecond_count;
}

void bsp_time_systick_irq(void)
{
    ++millisecond_count;
}
