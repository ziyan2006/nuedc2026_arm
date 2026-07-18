#include "arm_controller.h"

#include <math.h>
#include <stddef.h>

#include "arm_config.h"

#define ARM_FEEDBACK_REQUEST_PERIOD_MS 50u

static bool elapsed_exceeds(uint32_t now_ms, uint32_t then_ms, uint32_t limit_ms)
{
    return (int32_t)(now_ms - then_ms) > (int32_t)limit_ms;
}

static bool deadline_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void disable_motors(arm_controller_t *controller)
{
    unsigned int index;

    for (index = 0u; index < 2u; ++index) {
        if (controller->motors[index].disable != NULL) {
            (void)controller->motors[index].disable(controller->motors[index].context);
        }
    }
}

static arm_result_t enter_fault(arm_controller_t *controller, arm_result_t fault)
{
    disable_motors(controller);
    controller->fault = fault;
    controller->state = ARM_STATE_FAULT;
    controller->motion_completion = ARM_MOTION_COMPLETION_NONE;
    controller->settling = false;
    return fault;
}

static bool configure_motor(const arm_motor_port_t *motor)
{
    return motor->enable != NULL &&
           motor->set_position_mode != NULL &&
           motor->set_speed != NULL &&
           motor->request_angle != NULL &&
           motor->enable(motor->context) &&
           motor->set_position_mode(motor->context) &&
           motor->set_speed(motor->context, ARM_DEFAULT_SPEED_RPM) &&
           motor->request_angle(motor->context);
}

static bool request_feedback(arm_controller_t *controller)
{
    return controller->motors[0].request_angle != NULL &&
           controller->motors[1].request_angle != NULL &&
           controller->motors[0].request_angle(controller->motors[0].context) &&
           controller->motors[1].request_angle(controller->motors[1].context);
}

void arm_controller_init(arm_controller_t *controller,
                         arm_motor_port_t shoulder, arm_motor_port_t elbow,
                         uint32_t now_ms)
{
    if (controller == NULL) {
        return;
    }
    controller->state = ARM_STATE_DISABLED;
    controller->fault = ARM_RESULT_OK;
    controller->motors[0] = shoulder;
    controller->motors[1] = elbow;
    controller->current_deg[0] = 0.0f;
    controller->current_deg[1] = 0.0f;
    controller->target_deg[0] = 0.0f;
    controller->target_deg[1] = 0.0f;
    controller->feedback_valid[0] = false;
    controller->feedback_valid[1] = false;
    controller->feedback_ms[0] = now_ms;
    controller->feedback_ms[1] = now_ms;
    controller->enable_started_ms = now_ms;
    controller->motion_start_ms = now_ms;
    controller->settle_started_ms = now_ms;
    controller->zero_deadline_ms = now_ms;
    controller->next_feedback_request_ms = now_ms + ARM_DISABLED_FEEDBACK_PERIOD_MS;
    controller->motion_completion = ARM_MOTION_COMPLETION_NONE;
    controller->settling = false;
}

arm_result_t arm_controller_enable(arm_controller_t *controller, uint32_t now_ms)
{
    if (controller == NULL || controller->state != ARM_STATE_DISABLED) {
        return ARM_RESULT_INVALID_STATE;
    }
    controller->feedback_valid[0] = false;
    controller->feedback_valid[1] = false;
    controller->fault = ARM_RESULT_OK;
    controller->motion_completion = ARM_MOTION_COMPLETION_NONE;
    controller->settling = false;
    if (!configure_motor(&controller->motors[0]) ||
        !configure_motor(&controller->motors[1])) {
        return enter_fault(controller, ARM_RESULT_MOTOR_IO);
    }
    controller->enable_started_ms = now_ms;
    controller->next_feedback_request_ms = now_ms + ARM_FEEDBACK_REQUEST_PERIOD_MS;
    controller->state = ARM_STATE_ENABLING;
    return ARM_RESULT_OK;
}

arm_result_t arm_controller_disable(arm_controller_t *controller)
{
    if (controller == NULL) {
        return ARM_RESULT_INVALID_STATE;
    }
    disable_motors(controller);
    controller->state = ARM_STATE_DISABLED;
    controller->fault = ARM_RESULT_OK;
    controller->feedback_valid[0] = false;
    controller->feedback_valid[1] = false;
    controller->motion_completion = ARM_MOTION_COMPLETION_NONE;
    controller->settling = false;
    controller->next_feedback_request_ms = controller->feedback_ms[0] +
        ARM_DISABLED_FEEDBACK_PERIOD_MS;
    return ARM_RESULT_OK;
}

arm_result_t arm_controller_stop(arm_controller_t *controller)
{
    return arm_controller_disable(controller);
}

arm_result_t arm_controller_goto(arm_controller_t *controller,
                                 float x_mm, float y_mm, uint32_t now_ms)
{
    arm_ik_solution_t solution;
    arm_ik_status_t ik_status;
    int32_t shoulder_tenths;
    int32_t elbow_tenths;

    if (controller == NULL) {
        return ARM_RESULT_INVALID_STATE;
    }
    if (controller->state == ARM_STATE_MOVING) {
        return ARM_RESULT_BUSY;
    }
    if (controller->state != ARM_STATE_READY) {
        return ARM_RESULT_NOT_ENABLED;
    }
    ik_status = arm_inverse(x_mm, y_mm,
                            controller->current_deg[0], controller->current_deg[1],
                            &solution);
    if (ik_status == ARM_IK_UNREACHABLE) {
        return ARM_RESULT_UNREACHABLE;
    }
    if (ik_status == ARM_IK_JOINT_LIMIT) {
        return ARM_RESULT_JOINT_LIMIT;
    }
    if (ik_status != ARM_IK_OK) {
        return ARM_RESULT_INVALID_STATE;
    }
    if (controller->motors[0].set_position == NULL ||
        controller->motors[1].set_position == NULL) {
        return enter_fault(controller, ARM_RESULT_MOTOR_IO);
    }
    shoulder_tenths = (int32_t)lroundf(solution.shoulder_deg * 10.0f);
    elbow_tenths = (int32_t)lroundf(solution.elbow_deg * 10.0f);
    if (!controller->motors[0].set_position(controller->motors[0].context,
                                             shoulder_tenths) ||
        !controller->motors[1].set_position(controller->motors[1].context,
                                             elbow_tenths)) {
        return enter_fault(controller, ARM_RESULT_MOTOR_IO);
    }
    controller->target_deg[0] = solution.shoulder_deg;
    controller->target_deg[1] = solution.elbow_deg;
    controller->motion_start_ms = now_ms;
    controller->motion_completion = ARM_MOTION_COMPLETION_NONE;
    controller->settling = false;
    controller->state = ARM_STATE_MOVING;
    return ARM_RESULT_OK;
}

arm_result_t arm_controller_zero_prepare(arm_controller_t *controller, uint32_t now_ms)
{
    if (controller == NULL || controller->state != ARM_STATE_DISABLED) {
        return ARM_RESULT_INVALID_STATE;
    }
    controller->zero_deadline_ms = now_ms + ARM_ZERO_CONFIRM_TIMEOUT_MS;
    controller->state = ARM_STATE_ZERO_PENDING;
    return ARM_RESULT_OK;
}

arm_result_t arm_controller_zero_confirm(arm_controller_t *controller, uint32_t now_ms)
{
    unsigned int index;

    if (controller == NULL || controller->state != ARM_STATE_ZERO_PENDING) {
        return ARM_RESULT_INVALID_STATE;
    }
    if (deadline_reached(now_ms, controller->zero_deadline_ms)) {
        controller->state = ARM_STATE_DISABLED;
        return ARM_RESULT_INVALID_STATE;
    }
    for (index = 0u; index < 2u; ++index) {
        const arm_motor_port_t *motor = &controller->motors[index];
        if (motor->set_zero == NULL || motor->clear_turns == NULL ||
            !motor->set_zero(motor->context) ||
            !motor->clear_turns(motor->context)) {
            return enter_fault(controller, ARM_RESULT_MOTOR_IO);
        }
        controller->feedback_valid[index] = false;
    }
    controller->state = ARM_STATE_DISABLED;
    controller->next_feedback_request_ms = now_ms;
    return ARM_RESULT_OK;
}

void arm_controller_on_angle(arm_controller_t *controller, arm_joint_t joint,
                             float angle_deg, uint32_t now_ms)
{
    if (controller == NULL || joint > ARM_JOINT_ELBOW || !isfinite(angle_deg)) {
        return;
    }
    controller->current_deg[(unsigned int)joint] = angle_deg;
    controller->feedback_ms[(unsigned int)joint] = now_ms;
    controller->feedback_valid[(unsigned int)joint] = true;
}

void arm_controller_tick(arm_controller_t *controller, uint32_t now_ms)
{
    unsigned int index;

    if (controller == NULL || controller->state == ARM_STATE_FAULT) {
        return;
    }
    if (controller->state == ARM_STATE_DISABLED ||
        controller->state == ARM_STATE_ZERO_PENDING) {
        if (deadline_reached(now_ms, controller->next_feedback_request_ms)) {
            (void)request_feedback(controller);
            controller->next_feedback_request_ms = now_ms +
                ARM_DISABLED_FEEDBACK_PERIOD_MS;
        }
    }
    if (controller->state == ARM_STATE_ZERO_PENDING) {
        if (deadline_reached(now_ms, controller->zero_deadline_ms)) {
            controller->state = ARM_STATE_DISABLED;
        }
        return;
    }
    if (controller->state == ARM_STATE_DISABLED) {
        return;
    }
    if (deadline_reached(now_ms, controller->next_feedback_request_ms)) {
        if (!request_feedback(controller)) {
            (void)enter_fault(controller, ARM_RESULT_MOTOR_IO);
            return;
        }
        controller->next_feedback_request_ms = now_ms + ARM_FEEDBACK_REQUEST_PERIOD_MS;
    }
    if (controller->state == ARM_STATE_ENABLING) {
        if (controller->feedback_valid[0] && controller->feedback_valid[1]) {
            controller->state = ARM_STATE_READY;
        }
        else if (elapsed_exceeds(now_ms, controller->enable_started_ms,
                                 ARM_FEEDBACK_TIMEOUT_MS)) {
            (void)enter_fault(controller, ARM_RESULT_FEEDBACK_TIMEOUT);
        }
        return;
    }
    for (index = 0u; index < 2u; ++index) {
        if (!controller->feedback_valid[index] ||
            elapsed_exceeds(now_ms, controller->feedback_ms[index],
                            ARM_FEEDBACK_TIMEOUT_MS)) {
            (void)enter_fault(controller, ARM_RESULT_FEEDBACK_TIMEOUT);
            return;
        }
    }
    if (controller->state == ARM_STATE_MOVING) {
        const float shoulder_error = fabsf(controller->current_deg[0] -
                                            controller->target_deg[0]);
        const float elbow_error = fabsf(controller->current_deg[1] -
                                         controller->target_deg[1]);

        if (shoulder_error <= ARM_POSITION_TOLERANCE_DEG &&
            elbow_error <= ARM_POSITION_TOLERANCE_DEG) {
            controller->motion_completion = ARM_MOTION_COMPLETION_EXACT;
            controller->settling = false;
            controller->state = ARM_STATE_READY;
        }
        else if (shoulder_error <= ARM_SETTLED_TOLERANCE_DEG &&
                 elbow_error <= ARM_SETTLED_TOLERANCE_DEG) {
            if (!controller->settling) {
                controller->settling = true;
                controller->settle_started_ms = now_ms;
            }
            else if (deadline_reached(now_ms, controller->settle_started_ms +
                                               ARM_SETTLE_DURATION_MS)) {
                controller->motion_completion =
                    ARM_MOTION_COMPLETION_SETTLED_WITH_ERROR;
                controller->settling = false;
                controller->state = ARM_STATE_READY;
            }
        }
        else {
            controller->settling = false;
        }
        if (controller->state == ARM_STATE_MOVING && !controller->settling &&
            elapsed_exceeds(now_ms, controller->motion_start_ms,
                            ARM_MOTION_TIMEOUT_MS)) {
            (void)enter_fault(controller, ARM_RESULT_MOTION_TIMEOUT);
        }
    }
}

arm_state_t arm_controller_state(const arm_controller_t *controller)
{
    return controller == NULL ? ARM_STATE_FAULT : controller->state;
}

bool arm_controller_pid_tuning_allowed(const arm_controller_t *controller)
{
    return controller != NULL && controller->state == ARM_STATE_DISABLED;
}

arm_result_t arm_controller_fault(const arm_controller_t *controller)
{
    return controller == NULL ? ARM_RESULT_INVALID_STATE : controller->fault;
}

arm_motion_completion_t arm_controller_motion_completion(
    const arm_controller_t *controller)
{
    return controller == NULL ? ARM_MOTION_COMPLETION_NONE :
                                controller->motion_completion;
}

void arm_controller_current_point(const arm_controller_t *controller, arm_point_t *point)
{
    if (controller == NULL || point == NULL) {
        return;
    }
    arm_forward(controller->current_deg[0], controller->current_deg[1], point);
}
