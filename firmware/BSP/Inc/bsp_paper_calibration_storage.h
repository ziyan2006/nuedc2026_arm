#ifndef BSP_PAPER_CALIBRATION_STORAGE_H
#define BSP_PAPER_CALIBRATION_STORAGE_H

#include <stdbool.h>

#include "paper_calibration_persistence.h"

bool bsp_paper_calibration_storage_load(paper_calibration_record_t *record);
bool bsp_paper_calibration_storage_save(const paper_calibration_record_t *record);
bool bsp_paper_calibration_storage_clear(void);

#endif
