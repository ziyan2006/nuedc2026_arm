#ifndef BSP_SERIAL_H
#define BSP_SERIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BSP_MOTOR_SHOULDER = 0,
    BSP_MOTOR_ELBOW = 1
} bsp_motor_t;

void bsp_serial_init(void);
bool bsp_pc_take_line(char *line, size_t capacity);
void bsp_pc_write(const char *text);
bool bsp_motor_send(bsp_motor_t motor, const uint8_t *data, size_t length);
bool bsp_motor_take_frame(bsp_motor_t motor, uint8_t *frame,
                          size_t capacity, size_t *length);
bool bsp_wrist_send(const uint8_t *data, size_t length);
bool bsp_wrist_take_frame(uint8_t *frame, size_t capacity, size_t *length);
void bsp_serial_usart1_irq(void);
void bsp_serial_usart2_irq(void);
void bsp_serial_usart3_irq(void);
void bsp_serial_exti9_5_irq(void);
void bsp_serial_tim3_irq(void);
void bsp_serial_tim4_irq(void);

#endif
