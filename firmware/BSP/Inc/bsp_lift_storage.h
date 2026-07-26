#ifndef BSP_LIFT_STORAGE_H
#define BSP_LIFT_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

bool bsp_lift_storage_load(uint16_t *target_pulse_us);
bool bsp_lift_storage_save(uint16_t target_pulse_us);

#endif
