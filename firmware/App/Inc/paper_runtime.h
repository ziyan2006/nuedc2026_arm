#ifndef PAPER_RUNTIME_H
#define PAPER_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_controller.h"
#include "command_parser.h"
#include "lift_controller.h"

void paper_runtime_init(arm_controller_t *controller,
                        lift_controller_t *lift_controller,
                        bool joint_calibration_valid,
                        int16_t shoulder_offset_tenths,
                        int16_t elbow_offset_tenths);
void paper_runtime_update_joint_calibration(bool valid,
                                            int16_t shoulder_offset_tenths,
                                            int16_t elbow_offset_tenths);
bool paper_runtime_handle_command(const arm_command_t *command,
                                  uint32_t now_ms);
void paper_runtime_handle_vision(uint32_t now_ms);
void paper_runtime_tick(uint32_t now_ms);
void paper_runtime_abort(uint32_t now_ms);
void paper_runtime_write_status(void);

#endif
