#ifndef ARM_CONTROLLER_H
#define ARM_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_kinematics.h"
#include "gravity_compensation.h"

typedef enum {
    ARM_JOINT_SHOULDER = 0,
    ARM_JOINT_ELBOW = 1
} arm_joint_t;

typedef enum {
    ARM_STATE_DISABLED = 0,
    ARM_STATE_ENABLING,
    ARM_STATE_READY,
    ARM_STATE_MOVING,
    ARM_STATE_ZERO_PENDING,
    ARM_STATE_FAULT
} arm_state_t;

typedef enum {
    ARM_RESULT_OK = 0,
    ARM_RESULT_NOT_ENABLED,
    ARM_RESULT_BUSY,
    ARM_RESULT_UNREACHABLE,
    ARM_RESULT_JOINT_LIMIT,
    ARM_RESULT_FEEDBACK_TIMEOUT,
    ARM_RESULT_MOTION_TIMEOUT,
    ARM_RESULT_MOTOR_IO,
    ARM_RESULT_INVALID_STATE
} arm_result_t;

typedef enum {
    ARM_MOTION_COMPLETION_NONE = 0,
    ARM_MOTION_COMPLETION_EXACT,
    ARM_MOTION_COMPLETION_SETTLED_WITH_ERROR
} arm_motion_completion_t;

typedef struct {
    void *context;
    bool (*enable)(void *context);
    bool (*disable)(void *context);
    bool (*set_position_mode)(void *context);
    bool (*set_speed)(void *context, int16_t rpm);
    bool (*set_position)(void *context, int32_t angle_tenths);
    bool (*request_angle)(void *context);
    bool (*set_zero)(void *context);
    bool (*clear_turns)(void *context);
} arm_motor_port_t;

typedef struct {
    arm_state_t state;
    arm_result_t fault;
    arm_motor_port_t motors[2];
    float current_deg[2];
    float target_deg[2];
    bool feedback_valid[2];
    uint32_t feedback_ms[2];
    uint32_t enable_started_ms;
    uint32_t motion_start_ms;
    uint32_t settle_started_ms;
    uint32_t zero_deadline_ms;
    uint32_t next_feedback_request_ms;
    uint32_t next_motor_command_ms;
    uint32_t next_position_correction_ms;
    float position_correction_deg[2];
    arm_gravity_compensation_t gravity_compensation;
    arm_motion_completion_t motion_completion;
    bool settling;
} arm_controller_t;

void arm_controller_init(arm_controller_t *controller,
                         arm_motor_port_t shoulder, arm_motor_port_t elbow,
                         uint32_t now_ms);
arm_result_t arm_controller_enable(arm_controller_t *controller, uint32_t now_ms);
arm_result_t arm_controller_disable(arm_controller_t *controller);
arm_result_t arm_controller_stop(arm_controller_t *controller);
arm_result_t arm_controller_goto(arm_controller_t *controller,
                                 float x_mm, float y_mm, uint32_t now_ms);
arm_result_t arm_controller_goto_angles(arm_controller_t *controller,
                                       float shoulder_deg, float elbow_deg,
                                       uint32_t now_ms);
arm_result_t arm_controller_zero_prepare(arm_controller_t *controller, uint32_t now_ms);
arm_result_t arm_controller_zero_confirm(arm_controller_t *controller, uint32_t now_ms);
void arm_controller_on_angle(arm_controller_t *controller, arm_joint_t joint,
                             float angle_deg, uint32_t now_ms);
void arm_controller_tick(arm_controller_t *controller, uint32_t now_ms);
arm_state_t arm_controller_state(const arm_controller_t *controller);
bool arm_controller_pid_tuning_allowed(const arm_controller_t *controller);
arm_result_t arm_controller_gravity_configure(
    arm_controller_t *controller, float link1_gain_deg, float link2_gain_deg,
    float max_bias_deg, float ramp_deg_per_s, int8_t sign);
arm_result_t arm_controller_gravity_set_enabled(arm_controller_t *controller,
                                                bool enabled, uint32_t now_ms);
const arm_gravity_compensation_t *arm_controller_gravity(
    const arm_controller_t *controller);
arm_result_t arm_controller_fault(const arm_controller_t *controller);
arm_motion_completion_t arm_controller_motion_completion(
    const arm_controller_t *controller);
void arm_controller_current_point(const arm_controller_t *controller, arm_point_t *point);

#endif
