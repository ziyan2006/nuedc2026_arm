#include "arm_kinematics.h"

#include <math.h>
#include <stdbool.h>

#include "arm_config.h"

#define ARM_PI 3.14159265358979323846f
static float degrees_to_radians(float degrees)
{
    return degrees * ARM_PI / 180.0f;
}

static float radians_to_degrees(float radians)
{
    return radians * 180.0f / ARM_PI;
}

static float distance_to_range(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum - value;
    }
    if (value > maximum) {
        return value - maximum;
    }
    return 0.0f;
}

float arm_joint_angle_from_mechanical(float mechanical_deg,
                                      float zero_offset_deg,
                                      float direction,
                                      float minimum_deg,
                                      float maximum_deg)
{
    float delta;
    float best;
    float best_distance;
    float candidate;
    float candidate_distance;

    if (!isfinite(mechanical_deg) || !isfinite(zero_offset_deg) ||
        !isfinite(direction) || !isfinite(minimum_deg) ||
        !isfinite(maximum_deg) || minimum_deg > maximum_deg) {
        return NAN;
    }
    delta = mechanical_deg - zero_offset_deg;
    while (delta > 180.0f) {
        delta -= 360.0f;
    }
    while (delta < -180.0f) {
        delta += 360.0f;
    }
    best = direction * delta;
    best_distance = distance_to_range(best, minimum_deg, maximum_deg);

    candidate = best + 360.0f;
    candidate_distance = distance_to_range(candidate, minimum_deg, maximum_deg);
    if (candidate_distance < best_distance) {
        best = candidate;
        best_distance = candidate_distance;
    }
    candidate = direction * delta - 360.0f;
    candidate_distance = distance_to_range(candidate, minimum_deg, maximum_deg);
    if (candidate_distance < best_distance) {
        best = candidate;
    }
    return best;
}

static bool joint_solution_valid(float shoulder_deg, float elbow_deg)
{
    return shoulder_deg >= ARM_SHOULDER_MIN_DEG &&
           shoulder_deg <= ARM_SHOULDER_MAX_DEG &&
           elbow_deg >= ARM_ELBOW_MIN_DEG &&
           elbow_deg <= ARM_ELBOW_MAX_DEG;
}

static float wrapped_distance(float candidate_deg, float current_deg)
{
    float difference = candidate_deg - current_deg;

    while (difference > 180.0f) {
        difference -= 360.0f;
    }
    while (difference < -180.0f) {
        difference += 360.0f;
    }
    return fabsf(difference);
}

static void solve_branch(float x_mm, float y_mm, float elbow_rad,
                         arm_ik_solution_t *solution)
{
    const float shoulder_rad = atan2f(y_mm, x_mm) -
        atan2f(ARM_LINK_2_MM * sinf(elbow_rad),
               ARM_LINK_1_MM + ARM_LINK_2_MM * cosf(elbow_rad));

    solution->shoulder_deg = radians_to_degrees(shoulder_rad);
    solution->elbow_deg = radians_to_degrees(elbow_rad);
}

void arm_forward(float shoulder_deg, float elbow_deg, arm_point_t *point)
{
    const float shoulder_rad = degrees_to_radians(shoulder_deg);
    const float combined_rad = degrees_to_radians(shoulder_deg + elbow_deg);

    if (point == NULL) {
        return;
    }
    point->x_mm = ARM_LINK_1_MM * cosf(shoulder_rad) +
                  ARM_LINK_2_MM * cosf(combined_rad);
    point->y_mm = ARM_LINK_1_MM * sinf(shoulder_rad) +
                  ARM_LINK_2_MM * sinf(combined_rad);
}

arm_ik_status_t arm_inverse(float x_mm, float y_mm,
                            float current_shoulder_deg, float current_elbow_deg,
                            arm_ik_solution_t *solution)
{
    arm_ik_solution_t positive_branch;
    arm_ik_solution_t negative_branch;
    float cosine_elbow;
    float radius_mm;
    float minimum_reach_mm;
    float maximum_reach_mm;
    bool positive_valid;
    bool negative_valid;

    if (solution == NULL || !isfinite(x_mm) || !isfinite(y_mm) ||
        !isfinite(current_shoulder_deg) || !isfinite(current_elbow_deg)) {
        return ARM_IK_INVALID_ARGUMENT;
    }

    radius_mm = hypotf(x_mm, y_mm);
    minimum_reach_mm = fabsf(ARM_LINK_1_MM - ARM_LINK_2_MM);
    maximum_reach_mm = ARM_LINK_1_MM + ARM_LINK_2_MM;
    if (radius_mm > maximum_reach_mm + ARM_IK_EDGE_TOLERANCE_MM ||
        radius_mm < minimum_reach_mm - ARM_IK_EDGE_TOLERANCE_MM) {
        return ARM_IK_UNREACHABLE;
    }

    cosine_elbow = (x_mm * x_mm + y_mm * y_mm -
                    ARM_LINK_1_MM * ARM_LINK_1_MM -
                    ARM_LINK_2_MM * ARM_LINK_2_MM) /
                   (2.0f * ARM_LINK_1_MM * ARM_LINK_2_MM);
    if (cosine_elbow > 1.0f) {
        cosine_elbow = 1.0f;
    }
    else if (cosine_elbow < -1.0f) {
        cosine_elbow = -1.0f;
    }

    solve_branch(x_mm, y_mm, acosf(cosine_elbow), &positive_branch);
    solve_branch(x_mm, y_mm, -acosf(cosine_elbow), &negative_branch);
    positive_valid = joint_solution_valid(positive_branch.shoulder_deg,
                                          positive_branch.elbow_deg);
    negative_valid = joint_solution_valid(negative_branch.shoulder_deg,
                                          negative_branch.elbow_deg);
    if (!positive_valid && !negative_valid) {
        return ARM_IK_JOINT_LIMIT;
    }
    if (positive_valid && negative_valid) {
        const float positive_cost =
            wrapped_distance(positive_branch.shoulder_deg, current_shoulder_deg) +
            wrapped_distance(positive_branch.elbow_deg, current_elbow_deg);
        const float negative_cost =
            wrapped_distance(negative_branch.shoulder_deg, current_shoulder_deg) +
            wrapped_distance(negative_branch.elbow_deg, current_elbow_deg);
        *solution = positive_cost <= negative_cost ? positive_branch : negative_branch;
    }
    else {
        *solution = positive_valid ? positive_branch : negative_branch;
    }
    return ARM_IK_OK;
}
