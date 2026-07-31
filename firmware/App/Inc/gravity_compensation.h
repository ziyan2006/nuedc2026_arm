#ifndef GRAVITY_COMPENSATION_H
#define GRAVITY_COMPENSATION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool enabled;
    int8_t sign;
    float link1_gain_deg;
    float link2_gain_deg;
    float max_bias_deg;
    float ramp_deg_per_s;
    float target_bias_deg;
    float applied_bias_deg;
    uint32_t last_update_ms;
} arm_gravity_compensation_t;

void arm_gravity_compensation_init(arm_gravity_compensation_t *compensation,
                                   uint32_t now_ms);
bool arm_gravity_compensation_configure(
    arm_gravity_compensation_t *compensation, float link1_gain_deg,
    float link2_gain_deg, float max_bias_deg, float ramp_deg_per_s,
    int8_t sign);
void arm_gravity_compensation_set_enabled(
    arm_gravity_compensation_t *compensation, bool enabled, uint32_t now_ms);
bool arm_gravity_compensation_update(
    arm_gravity_compensation_t *compensation, float shoulder_deg,
    float elbow_deg, uint32_t now_ms);
float arm_gravity_compensation_bias_deg(
    const arm_gravity_compensation_t *compensation);

#endif
