#include "gravity_compensation.h"

#include <math.h>
#include <stddef.h>

#define ARM_GRAVITY_PI 3.14159265358979323846f
#define ARM_GRAVITY_MAX_GAIN_DEG 12.0f
#define ARM_GRAVITY_MAX_BIAS_DEG 8.0f
#define ARM_GRAVITY_MAX_RAMP_DEG_PER_S 20.0f
#define ARM_GRAVITY_DEFAULT_MAX_BIAS_DEG 4.0f
#define ARM_GRAVITY_DEFAULT_RAMP_DEG_PER_S 2.0f
#define ARM_GRAVITY_BIAS_EPSILON_DEG 0.001f

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float degrees_to_radians(float degrees)
{
    return degrees * ARM_GRAVITY_PI / 180.0f;
}

void arm_gravity_compensation_init(arm_gravity_compensation_t *compensation,
                                   uint32_t now_ms)
{
    if (compensation == NULL) {
        return;
    }

    compensation->enabled = false;
    compensation->sign = -1;
    compensation->link1_gain_deg = 0.0f;
    compensation->link2_gain_deg = 0.0f;
    compensation->max_bias_deg = ARM_GRAVITY_DEFAULT_MAX_BIAS_DEG;
    compensation->ramp_deg_per_s = ARM_GRAVITY_DEFAULT_RAMP_DEG_PER_S;
    compensation->target_bias_deg = 0.0f;
    compensation->applied_bias_deg = 0.0f;
    compensation->last_update_ms = now_ms;
}

bool arm_gravity_compensation_configure(
    arm_gravity_compensation_t *compensation, float link1_gain_deg,
    float link2_gain_deg, float max_bias_deg, float ramp_deg_per_s,
    int8_t sign)
{
    if (compensation == NULL || !isfinite(link1_gain_deg) ||
        !isfinite(link2_gain_deg) || !isfinite(max_bias_deg) ||
        !isfinite(ramp_deg_per_s) || sign < -1 || sign > 1 || sign == 0 ||
        fabsf(link1_gain_deg) > ARM_GRAVITY_MAX_GAIN_DEG ||
        fabsf(link2_gain_deg) > ARM_GRAVITY_MAX_GAIN_DEG ||
        max_bias_deg < 0.0f || max_bias_deg > ARM_GRAVITY_MAX_BIAS_DEG ||
        ramp_deg_per_s <= 0.0f ||
        ramp_deg_per_s > ARM_GRAVITY_MAX_RAMP_DEG_PER_S) {
        return false;
    }

    compensation->link1_gain_deg = link1_gain_deg;
    compensation->link2_gain_deg = link2_gain_deg;
    compensation->max_bias_deg = max_bias_deg;
    compensation->ramp_deg_per_s = ramp_deg_per_s;
    compensation->sign = sign;
    return true;
}

void arm_gravity_compensation_set_enabled(
    arm_gravity_compensation_t *compensation, bool enabled, uint32_t now_ms)
{
    if (compensation == NULL) {
        return;
    }

    compensation->enabled = enabled;
    compensation->target_bias_deg = 0.0f;
    compensation->applied_bias_deg = 0.0f;
    compensation->last_update_ms = now_ms;
}

bool arm_gravity_compensation_update(
    arm_gravity_compensation_t *compensation, float shoulder_deg,
    float elbow_deg, uint32_t now_ms)
{
    float model_bias_deg;
    float delta_deg;
    float maximum_step_deg;
    uint32_t elapsed_ms;

    if (compensation == NULL || !compensation->enabled ||
        !isfinite(shoulder_deg) || !isfinite(elbow_deg)) {
        return false;
    }

    model_bias_deg = compensation->link1_gain_deg *
        cosf(degrees_to_radians(shoulder_deg)) +
        compensation->link2_gain_deg *
        cosf(degrees_to_radians(shoulder_deg + elbow_deg));
    compensation->target_bias_deg = (float)compensation->sign * clamp_float(
        model_bias_deg, -compensation->max_bias_deg,
        compensation->max_bias_deg);

    elapsed_ms = now_ms - compensation->last_update_ms;
    compensation->last_update_ms = now_ms;
    maximum_step_deg = compensation->ramp_deg_per_s *
        ((float)elapsed_ms / 1000.0f);
    delta_deg = compensation->target_bias_deg - compensation->applied_bias_deg;
    if (fabsf(delta_deg) <= ARM_GRAVITY_BIAS_EPSILON_DEG ||
        maximum_step_deg <= 0.0f) {
        return false;
    }

    compensation->applied_bias_deg += clamp_float(
        delta_deg, -maximum_step_deg, maximum_step_deg);
    return true;
}

float arm_gravity_compensation_bias_deg(
    const arm_gravity_compensation_t *compensation)
{
    return compensation == NULL ? 0.0f : compensation->applied_bias_deg;
}
