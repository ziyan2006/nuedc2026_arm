#ifndef BSP_VISION_UART_H
#define BSP_VISION_UART_H

#include <stdbool.h>
#include <stddef.h>

void bsp_vision_uart_init(void);
bool bsp_vision_uart_take_line(char *line, size_t capacity);
void bsp_vision_uart_write(const char *text);
void bsp_vision_uart_irq(void);

#endif
