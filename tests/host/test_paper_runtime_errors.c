#include <stdbool.h>
#include <string.h>

#include "paper_runtime_errors.h"
#include "test_common.h"

static int test_host_errors(void)
{
    ASSERT_TRUE(paper_runtime_host_error(ARM_RESULT_OK) == NULL);
    ASSERT_TRUE(strcmp(paper_runtime_host_error(ARM_RESULT_NOT_ENABLED), "NOT_ENABLED") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_host_error(ARM_RESULT_BUSY), "BUSY") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_host_error(ARM_RESULT_JOINT_LIMIT), "JOINT_LIMIT") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_host_error(ARM_RESULT_MOTOR_IO), "MOTOR_IO") == 0);
    return 0;
}

static int test_task_errors(void)
{
    ASSERT_TRUE(paper_runtime_task_error(ARM_RESULT_OK, false) == NULL);
    ASSERT_TRUE(strcmp(paper_runtime_task_error(ARM_RESULT_UNREACHABLE, false), "UNREACHABLE_SOURCE") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_task_error(ARM_RESULT_JOINT_LIMIT, true), "UNREACHABLE_TARGET") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_task_error(ARM_RESULT_BUSY, false), "BUSY") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_task_error(ARM_RESULT_NOT_ENABLED, true), "BUSY") == 0);
    ASSERT_TRUE(strcmp(paper_runtime_task_error(ARM_RESULT_MOTOR_IO, true), "MOTOR_IO") == 0);
    return 0;
}

int main(void)
{
    ASSERT_EQ_INT(0, test_host_errors());
    ASSERT_EQ_INT(0, test_task_errors());
    return 0;
}
