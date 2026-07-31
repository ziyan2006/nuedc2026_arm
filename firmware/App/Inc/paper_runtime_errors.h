#ifndef PAPER_RUNTIME_ERRORS_H
#define PAPER_RUNTIME_ERRORS_H

#include <stdbool.h>

#include "arm_controller.h"

const char *paper_runtime_host_error(arm_result_t result);
const char *paper_runtime_task_error(arm_result_t result, bool target);

#endif
