#ifndef ARM_KINEMATICS_H
#define ARM_KINEMATICS_H

typedef struct {
    float x_mm;
    float y_mm;
} arm_point_t;

typedef struct {
    float shoulder_deg;
    float elbow_deg;
} arm_ik_solution_t;

typedef enum {
    ARM_IK_OK = 0,
    ARM_IK_UNREACHABLE,
    ARM_IK_JOINT_LIMIT,
    ARM_IK_INVALID_ARGUMENT
} arm_ik_status_t;

void arm_forward(float shoulder_deg, float elbow_deg, arm_point_t *point);
arm_ik_status_t arm_inverse(float x_mm, float y_mm,
                            float current_shoulder_deg, float current_elbow_deg,
                            arm_ik_solution_t *solution);
float arm_joint_angle_from_mechanical(float mechanical_deg,
                                      float zero_offset_deg,
                                      float direction,
                                      float minimum_deg,
                                      float maximum_deg);

#endif
