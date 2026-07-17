#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

void bsp_time_init(void);
uint32_t bsp_time_now_ms(void);
void bsp_time_systick_irq(void);

#endif
