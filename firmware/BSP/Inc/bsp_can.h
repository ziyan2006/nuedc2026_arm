#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_CAN_FRAME_LENGTH 8u

typedef struct {
    uint16_t standard_id;
    uint8_t data[BSP_CAN_FRAME_LENGTH];
} bsp_can_frame_t;

void bsp_can_init(void);
bool bsp_can_send(uint16_t standard_id, const uint8_t *data);
bool bsp_can_take_frame(bsp_can_frame_t *frame);
uint8_t bsp_can_last_error_code(void);
uint8_t bsp_can_transmit_error_count(void);
uint8_t bsp_can_receive_error_count(void);

#endif
