#ifndef BSP_ARM_CALIBRATION_STORAGE_H
#define BSP_ARM_CALIBRATION_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

bool bsp_arm_calibration_storage_load(int16_t *shoulder_offset_tenths,
                                      int16_t *elbow_offset_tenths);
bool bsp_arm_calibration_storage_save(int16_t shoulder_offset_tenths,
                                      int16_t elbow_offset_tenths);

#endif
