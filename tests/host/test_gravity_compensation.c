#include "gravity_compensation.h"
#include "test_common.h"

int main(void)
{
    arm_gravity_compensation_t compensation;

    arm_gravity_compensation_init(&compensation, 0u);
    ASSERT_TRUE(!compensation.enabled);
    ASSERT_NEAR(0.0f, arm_gravity_compensation_bias_deg(&compensation), 0.001f);
    ASSERT_TRUE(!arm_gravity_compensation_configure(
        &compensation, 1.0f, 1.0f, 4.0f, 2.0f, 0));
    ASSERT_TRUE(arm_gravity_compensation_configure(
        &compensation, 1.0f, 2.0f, 4.0f, 2.0f, -1));
    arm_gravity_compensation_set_enabled(&compensation, true, 0u);

    ASSERT_TRUE(arm_gravity_compensation_update(
        &compensation, 0.0f, 0.0f, 1000u));
    ASSERT_NEAR(-2.0f, arm_gravity_compensation_bias_deg(&compensation), 0.001f);
    ASSERT_TRUE(arm_gravity_compensation_update(
        &compensation, 0.0f, 0.0f, 2000u));
    ASSERT_NEAR(-3.0f, arm_gravity_compensation_bias_deg(&compensation), 0.001f);

    ASSERT_TRUE(arm_gravity_compensation_configure(
        &compensation, 10.0f, 10.0f, 1.5f, 20.0f, 1));
    ASSERT_TRUE(arm_gravity_compensation_update(
        &compensation, 0.0f, 0.0f, 3000u));
    ASSERT_NEAR(1.5f, arm_gravity_compensation_bias_deg(&compensation), 0.001f);

    arm_gravity_compensation_set_enabled(&compensation, false, 3001u);
    ASSERT_NEAR(0.0f, arm_gravity_compensation_bias_deg(&compensation), 0.001f);
    ASSERT_TRUE(!arm_gravity_compensation_update(
        &compensation, 0.0f, 0.0f, 4000u));
    return 0;
}
