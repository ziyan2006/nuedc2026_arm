#include "paper_runtime_errors.h"

#include <stddef.h>

const char *paper_runtime_host_error(arm_result_t result)
{
    switch (result) {
    case ARM_RESULT_OK:
        return NULL;
    case ARM_RESULT_NOT_ENABLED:
        return "NOT_ENABLED";
    case ARM_RESULT_BUSY:
        return "BUSY";
    case ARM_RESULT_UNREACHABLE:
        return "UNREACHABLE";
    case ARM_RESULT_JOINT_LIMIT:
        return "JOINT_LIMIT";
    case ARM_RESULT_FEEDBACK_TIMEOUT:
        return "FEEDBACK_TIMEOUT";
    case ARM_RESULT_MOTION_TIMEOUT:
        return "MOTION_TIMEOUT";
    case ARM_RESULT_MOTOR_IO:
        return "MOTOR_IO";
    case ARM_RESULT_INVALID_STATE:
    default:
        return "INVALID_COMMAND";
    }
}

const char *paper_runtime_task_error(arm_result_t result, bool target)
{
    switch (result) {
    case ARM_RESULT_OK:
        return NULL;
    case ARM_RESULT_BUSY:
    case ARM_RESULT_NOT_ENABLED:
        return "BUSY";
    case ARM_RESULT_UNREACHABLE:
    case ARM_RESULT_JOINT_LIMIT:
        return target ? "UNREACHABLE_TARGET" : "UNREACHABLE_SOURCE";
    case ARM_RESULT_FEEDBACK_TIMEOUT:
        return "FEEDBACK_TIMEOUT";
    case ARM_RESULT_MOTION_TIMEOUT:
        return "MOTION_TIMEOUT";
    case ARM_RESULT_MOTOR_IO:
    case ARM_RESULT_INVALID_STATE:
    default:
        return "MOTOR_IO";
    }
}
