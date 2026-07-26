#ifndef BSP_MAGNET_H
#define BSP_MAGNET_H

#include <stdbool.h>

void bsp_magnet_init(void);
void bsp_magnet_set(bool enabled);
bool bsp_magnet_is_enabled(void);

#endif
