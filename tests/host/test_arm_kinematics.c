#include <math.h>

#include "arm_config.h"
#include "arm_kinematics.h"
#include "test_common.h"

int main(void)
{
    arm_point_t point;
    arm_ik_solution_t solution;

    ASSERT_NEAR(1.0f, ARM_SHOULDER_DIRECTION, 0.001f);
    ASSERT_NEAR(-1.0f, ARM_ELBOW_DIRECTION, 0.001f);

    ASSERT_NEAR(180.9f,
                arm_joint_angle_from_mechanical(225.2f, 44.3f, 1.0f,
                                                0.0f, 180.0f),
                0.05f);
    ASSERT_NEAR(20.0f,
                arm_joint_angle_from_mechanical(10.0f, 350.0f, 1.0f,
                                                0.0f, 180.0f),
                0.05f);

    arm_forward(0.0f, 0.0f, &point);
    ASSERT_NEAR(ARM_LINK_1_MM + ARM_LINK_2_MM, point.x_mm, 0.02f);
    ASSERT_NEAR(0.0f, point.y_mm, 0.02f);

    ASSERT_EQ_INT(ARM_IK_OK,
                  arm_inverse(122.69f, 122.69f, 0.0f, 0.0f, &solution));
    ASSERT_TRUE(solution.shoulder_deg >= ARM_SHOULDER_MIN_DEG);
    ASSERT_TRUE(solution.shoulder_deg <= ARM_SHOULDER_MAX_DEG);
    ASSERT_TRUE(solution.elbow_deg >= ARM_ELBOW_MIN_DEG);
    ASSERT_TRUE(solution.elbow_deg <= ARM_ELBOW_MAX_DEG);

    arm_forward(solution.shoulder_deg, solution.elbow_deg, &point);
    ASSERT_NEAR(122.69f, point.x_mm, 0.05f);
    ASSERT_NEAR(122.69f, point.y_mm, 0.05f);

    ASSERT_EQ_INT(ARM_IK_UNREACHABLE,
                  arm_inverse(304.0f, 0.0f, 0.0f, 0.0f, &solution));
    ASSERT_EQ_INT(ARM_IK_OK,
                  arm_inverse(-(ARM_LINK_1_MM + ARM_LINK_2_MM), 0.0f,
                              0.0f, 0.0f, &solution));
    ASSERT_NEAR(180.0f, solution.shoulder_deg, 0.1f);
    ASSERT_NEAR(0.0f, solution.elbow_deg, 1.0f);
    ASSERT_EQ_INT(ARM_IK_OK,
                  arm_inverse(ARM_LINK_1_MM + ARM_LINK_2_MM, 0.0f,
                              0.0f, 0.0f, &solution));
    ASSERT_NEAR(0.0f, solution.shoulder_deg, 0.05f);
    ASSERT_NEAR(0.0f, solution.elbow_deg, 0.05f);
    ASSERT_EQ_INT(ARM_IK_OK,
                  arm_inverse(ARM_LINK_1_MM + ARM_LINK_2_MM + 0.02f, 0.0f,
                              0.0f, 0.0f, &solution));
    ASSERT_NEAR(0.0f, solution.shoulder_deg, 0.05f);
    ASSERT_NEAR(0.0f, solution.elbow_deg, 0.05f);

    ASSERT_EQ_INT(ARM_IK_INVALID_ARGUMENT,
                  arm_inverse(NAN, 0.0f, 0.0f, 0.0f, &solution));
    ASSERT_EQ_INT(ARM_IK_INVALID_ARGUMENT,
                  arm_inverse(10.0f, 10.0f, 0.0f, 0.0f, NULL));
    return 0;
}
