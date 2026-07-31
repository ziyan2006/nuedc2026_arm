#include "paper_runtime.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "arm_config.h"
#include "bsp_magnet.h"
#include "bsp_paper_calibration_storage.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "bsp_vision_uart.h"
#include "bsp_wrist_servo.h"
#include "maix_protocol.h"
#include "paper_calibration.h"
#include "paper_runtime_errors.h"

#define PAPER_RUNTIME_RESPONSE_MAX 384u
#define PAPER_PICK_DWELL_MS 300u
#define PAPER_ROTATE_DWELL_MS 500u
#define PAPER_RELEASE_DWELL_MS 300u
#define PAPER_WRIST_DIRECTION 1.0f

typedef enum {
    PAPER_TASK_IDLE = 0,
    PAPER_TASK_MOVING_SOURCE,
    PAPER_TASK_WAIT_PICK_BOTTOM,
    PAPER_TASK_PICK_DWELL,
    PAPER_TASK_WAIT_LIFT_TOP,
    PAPER_TASK_MOVING_TARGET,
    PAPER_TASK_ROTATE_DWELL,
    PAPER_TASK_WAIT_PLACE_BOTTOM,
    PAPER_TASK_RELEASE_DWELL,
    PAPER_TASK_WAIT_RETURN_TOP
} paper_task_stage_t;

typedef struct {
    bool active;
    paper_task_stage_t stage;
    uint16_t sequence;
    arm_point_t source;
    arm_point_t target;
    arm_ik_solution_t source_solution;
    arm_ik_solution_t target_solution;
    int32_t wrist_target_tenths;
    uint32_t deadline_ms;
} paper_task_context_t;

static arm_controller_t *arm;
static lift_controller_t *lift;
static paper_calibration_t calibration;
static bool calibration_saved;
static bool calibration_stale;
static bool joint_calibration_valid;
static int16_t joint_shoulder_offset_tenths;
static int16_t joint_elbow_offset_tenths;
static paper_task_context_t task;
static bool maix_armed;
static bool maix_ready_pending;
static uint16_t maix_arm_sequence;
static bool last_task_valid;
static bool last_task_success;
static uint16_t last_task_sequence;
static const char *last_task_error;

static bool deadline_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static uint16_t geometry_signature(void)
{
    const uint16_t link_1_tenths = (uint16_t)lroundf(ARM_LINK_1_MM * 10.0f);
    const uint16_t link_2_tenths = (uint16_t)lroundf(ARM_LINK_2_MM * 10.0f);

    return (uint16_t)(0xA402u ^ link_1_tenths ^
                      (uint16_t)((link_2_tenths << 5u) |
                                 (link_2_tenths >> 11u)));
}

static void format_tenths(int32_t value, char *buffer, size_t capacity)
{
    const bool negative = value < 0;
    uint32_t magnitude = negative ? (uint32_t)(-value) : (uint32_t)value;

    (void)snprintf(buffer, capacity, "%s%lu.%lu", negative ? "-" : "",
                   (unsigned long)(magnitude / 10u),
                   (unsigned long)(magnitude % 10u));
}

static int32_t to_tenths(float value)
{
    return (int32_t)lroundf(value * 10.0f);
}

static const char *calibration_state_name(void)
{
    if (calibration_stale) {
        return "STALE";
    }
    if (calibration_saved && calibration.fitted) {
        return "SAVED";
    }
    if (calibration.captured_mask != 0u) {
        return "STAGED";
    }
    return "NONE";
}

static bool feedback_ready(uint32_t now_ms)
{
    return arm != NULL && arm->feedback_valid[0] && arm->feedback_valid[1] &&
           (uint32_t)(now_ms - arm->feedback_ms[0]) <= ARM_FEEDBACK_TIMEOUT_MS &&
           (uint32_t)(now_ms - arm->feedback_ms[1]) <= ARM_FEEDBACK_TIMEOUT_MS;
}

static paper_corner_t command_corner(arm_command_paper_corner_t corner)
{
    switch (corner) {
    case ARM_COMMAND_PAPER_CORNER_RB:
        return PAPER_CORNER_RB;
    case ARM_COMMAND_PAPER_CORNER_RT:
        return PAPER_CORNER_RT;
    case ARM_COMMAND_PAPER_CORNER_LT:
        return PAPER_CORNER_LT;
    case ARM_COMMAND_PAPER_CORNER_LB:
    default:
        return PAPER_CORNER_LB;
    }
}

static uint8_t expected_capture_mask(paper_corner_t corner)
{
    switch (corner) {
    case PAPER_CORNER_LB:
        return 0u;
    case PAPER_CORNER_RB:
        return PAPER_CORNER_MASK(PAPER_CORNER_LB);
    case PAPER_CORNER_RT:
        return PAPER_CORNER_MASK(PAPER_CORNER_LB) |
               PAPER_CORNER_MASK(PAPER_CORNER_RB);
    case PAPER_CORNER_LT:
        return PAPER_CORNER_MASK(PAPER_CORNER_LB) |
               PAPER_CORNER_MASK(PAPER_CORNER_RB) |
               PAPER_CORNER_MASK(PAPER_CORNER_RT);
    default:
        return 0xFFu;
    }
}

static void write_fit(void)
{
    char response[160];
    char scale[20];
    char rotation[20];
    char rms[20];
    char maximum[20];

    format_tenths(to_tenths(calibration.scale), scale, sizeof(scale));
    format_tenths(to_tenths(calibration.rotation_deg), rotation, sizeof(rotation));
    format_tenths(to_tenths(calibration.rms_error_mm), rms, sizeof(rms));
    format_tenths(to_tenths(calibration.max_error_mm), maximum, sizeof(maximum));
    (void)snprintf(response, sizeof(response),
                   "PAPER FIT SCALE=%s ROTATION=%s RMS=%s MAX_ERROR=%s\r\n",
                   scale, rotation, rms, maximum);
    bsp_pc_write(response);
}

void paper_runtime_write_status(void)
{
    char response[PAPER_RUNTIME_RESPONSE_MAX];
    char corner_x[PAPER_CORNER_COUNT][20];
    char corner_y[PAPER_CORNER_COUNT][20];
    char scale[20];
    char rotation[20];
    char rms[20];
    char maximum[20];
    unsigned int corner;

    for (corner = 0u; corner < PAPER_CORNER_COUNT; ++corner) {
        format_tenths(to_tenths(calibration.arm_corners[corner].x_mm),
                      corner_x[corner], sizeof(corner_x[corner]));
        format_tenths(to_tenths(calibration.arm_corners[corner].y_mm),
                      corner_y[corner], sizeof(corner_y[corner]));
    }
    format_tenths(to_tenths(calibration.scale), scale, sizeof(scale));
    format_tenths(to_tenths(calibration.rotation_deg), rotation, sizeof(rotation));
    format_tenths(to_tenths(calibration.rms_error_mm), rms, sizeof(rms));
    format_tenths(to_tenths(calibration.max_error_mm), maximum, sizeof(maximum));
    (void)snprintf(response, sizeof(response),
                   "PAPER STATUS STATE=%s MASK=%u SCALE=%s ROTATION=%s RMS=%s "
                   "MAX_ERROR=%s LB_X=%s LB_Y=%s RB_X=%s RB_Y=%s "
                   "RT_X=%s RT_Y=%s LT_X=%s LT_Y=%s\r\n",
                   calibration_state_name(), (unsigned int)calibration.captured_mask,
                   scale, rotation, rms, maximum,
                   corner_x[0], corner_y[0], corner_x[1], corner_y[1],
                   corner_x[2], corner_y[2], corner_x[3], corner_y[3]);
    bsp_pc_write(response);
}

static void load_calibration(void)
{
    paper_calibration_record_t record;

    paper_calibration_reset(&calibration);
    calibration_saved = false;
    calibration_stale = false;
    if (!bsp_paper_calibration_storage_load(&record)) {
        return;
    }
    calibration = record.calibration;
    calibration_saved = true;
    calibration_stale = !joint_calibration_valid ||
        record.geometry_signature != geometry_signature() ||
        record.shoulder_offset_tenths != joint_shoulder_offset_tenths ||
        record.elbow_offset_tenths != joint_elbow_offset_tenths;
}

void paper_runtime_init(arm_controller_t *controller,
                        lift_controller_t *lift_controller,
                        bool joint_valid,
                        int16_t shoulder_offset_tenths,
                        int16_t elbow_offset_tenths)
{
    arm = controller;
    lift = lift_controller;
    joint_calibration_valid = joint_valid;
    joint_shoulder_offset_tenths = shoulder_offset_tenths;
    joint_elbow_offset_tenths = elbow_offset_tenths;
    memset(&task, 0, sizeof(task));
    maix_armed = false;
    maix_ready_pending = false;
    last_task_valid = false;
    load_calibration();
}

void paper_runtime_update_joint_calibration(bool valid,
                                            int16_t shoulder_offset_tenths,
                                            int16_t elbow_offset_tenths)
{
    if (calibration.captured_mask != 0u &&
        (valid != joint_calibration_valid ||
         shoulder_offset_tenths != joint_shoulder_offset_tenths ||
         elbow_offset_tenths != joint_elbow_offset_tenths)) {
        calibration_stale = true;
    }
    joint_calibration_valid = valid;
    joint_shoulder_offset_tenths = shoulder_offset_tenths;
    joint_elbow_offset_tenths = elbow_offset_tenths;
}

static void maix_send_payload(const char *payload)
{
    char frame[192];

    if (maix_protocol_format(frame, sizeof(frame), payload) > 0u) {
        bsp_vision_uart_write(frame);
    }
}

static void maix_send_error(uint16_t sequence, const char *error)
{
    char payload[96];

    (void)snprintf(payload, sizeof(payload), "ERR,%u,%s",
                   (unsigned int)sequence, error);
    maix_send_payload(payload);
}

static const char *task_state_name(void)
{
    switch (task.stage) {
    case PAPER_TASK_MOVING_SOURCE:
        return "MOVING_SOURCE";
    case PAPER_TASK_WAIT_PICK_BOTTOM:
    case PAPER_TASK_PICK_DWELL:
        return "PICKING";
    case PAPER_TASK_WAIT_LIFT_TOP:
        return "LIFTING";
    case PAPER_TASK_MOVING_TARGET:
        return "MOVING_TARGET";
    case PAPER_TASK_ROTATE_DWELL:
        return "ROTATING";
    case PAPER_TASK_WAIT_PLACE_BOTTOM:
    case PAPER_TASK_RELEASE_DWELL:
        return "PLACING";
    case PAPER_TASK_WAIT_RETURN_TOP:
        return "RETURNING";
    case PAPER_TASK_IDLE:
    default:
        return maix_armed ? "READY" : "DISARMED";
    }
}

static void maix_send_state(uint16_t sequence)
{
    char payload[96];

    (void)snprintf(payload, sizeof(payload), "STATE,%u,%s",
                   (unsigned int)sequence, task_state_name());
    maix_send_payload(payload);
}

static void set_task_stage(paper_task_stage_t stage)
{
    task.stage = stage;
    maix_send_state(task.sequence);
}

static bool append_ik_solution(float x_mm, float y_mm, float elbow_seed,
                               arm_ik_solution_t solutions[2],
                               unsigned int *count)
{
    arm_ik_solution_t solution;
    unsigned int index;

    if (arm_inverse(x_mm, y_mm, 90.0f, elbow_seed, &solution) != ARM_IK_OK) {
        return false;
    }
    for (index = 0u; index < *count; ++index) {
        if (fabsf(solutions[index].shoulder_deg - solution.shoulder_deg) < 0.1f &&
            fabsf(solutions[index].elbow_deg - solution.elbow_deg) < 0.1f) {
            return true;
        }
    }
    if (*count < 2u) {
        solutions[(*count)++] = solution;
    }
    return true;
}

typedef enum {
    TASK_PLAN_OK = 0,
    TASK_PLAN_SOURCE,
    TASK_PLAN_TARGET,
    TASK_PLAN_WRIST
} task_plan_result_t;

static task_plan_result_t plan_task(float source_x_mm, float source_y_mm,
                                    float target_x_mm, float target_y_mm,
                                    float requested_rotation_deg)
{
    arm_ik_solution_t source_solutions[2];
    arm_ik_solution_t target_solutions[2];
    unsigned int source_count = 0u;
    unsigned int target_count = 0u;
    unsigned int source_index;
    unsigned int target_index;
    float best_cost = 1.0e9f;
    bool found = false;

    {
        paper_point_t mapped_source;

        if (!paper_calibration_transform(&calibration, source_x_mm, source_y_mm,
                                         &mapped_source)) {
            return TASK_PLAN_SOURCE;
        }
        task.source.x_mm = mapped_source.x_mm;
        task.source.y_mm = mapped_source.y_mm;
    }
    if (!append_ik_solution(task.source.x_mm, task.source.y_mm, 150.0f,
                            source_solutions, &source_count)) {
        return TASK_PLAN_SOURCE;
    }
    (void)append_ik_solution(task.source.x_mm, task.source.y_mm, -150.0f,
                             source_solutions, &source_count);
    {
        paper_point_t mapped_target;

        if (!paper_calibration_transform(&calibration, target_x_mm, target_y_mm,
                                         &mapped_target)) {
            return TASK_PLAN_TARGET;
        }
        task.target.x_mm = mapped_target.x_mm;
        task.target.y_mm = mapped_target.y_mm;
    }
    if (!append_ik_solution(task.target.x_mm, task.target.y_mm, 150.0f,
                            target_solutions, &target_count)) {
        return TASK_PLAN_TARGET;
    }
    (void)append_ik_solution(task.target.x_mm, task.target.y_mm, -150.0f,
                             target_solutions, &target_count);

    while (requested_rotation_deg > 180.0f) {
        requested_rotation_deg -= 360.0f;
    }
    while (requested_rotation_deg < -180.0f) {
        requested_rotation_deg += 360.0f;
    }
    for (source_index = 0u; source_index < source_count; ++source_index) {
        for (target_index = 0u; target_index < target_count; ++target_index) {
            const float source_forearm = source_solutions[source_index].shoulder_deg +
                                         source_solutions[source_index].elbow_deg;
            const float target_forearm = target_solutions[target_index].shoulder_deg +
                                         target_solutions[target_index].elbow_deg;
            const float wrist_deg = 135.0f + PAPER_WRIST_DIRECTION *
                (requested_rotation_deg - (target_forearm - source_forearm));
            float cost;

            if (wrist_deg < 0.0f || wrist_deg > 270.0f) {
                continue;
            }
            cost = fabsf(arm->current_deg[0] -
                         source_solutions[source_index].shoulder_deg) +
                   fabsf(arm->current_deg[1] -
                         source_solutions[source_index].elbow_deg) +
                   fabsf(source_solutions[source_index].shoulder_deg -
                         target_solutions[target_index].shoulder_deg) +
                   fabsf(source_solutions[source_index].elbow_deg -
                         target_solutions[target_index].elbow_deg);
            if ((source_solutions[source_index].elbow_deg < 0.0f) !=
                (target_solutions[target_index].elbow_deg < 0.0f)) {
                cost += 1000.0f;
            }
            if (!found || cost < best_cost) {
                best_cost = cost;
                task.source_solution = source_solutions[source_index];
                task.target_solution = target_solutions[target_index];
                task.wrist_target_tenths = (int32_t)lroundf(wrist_deg * 10.0f);
                found = true;
            }
        }
    }
    return found ? TASK_PLAN_OK : TASK_PLAN_WRIST;
}

static void finish_task(bool success, const char *error)
{
    char payload[96];

    last_task_valid = true;
    last_task_success = success;
    last_task_sequence = task.sequence;
    last_task_error = error;
    task.active = false;
    task.stage = PAPER_TASK_IDLE;
    if (success) {
        (void)snprintf(payload, sizeof(payload), "DONE,%u,OK",
                       (unsigned int)task.sequence);
        maix_send_payload(payload);
    }
    else {
        maix_send_error(task.sequence, error);
    }
}

static const char *arm_fault_error(void)
{
    switch (arm_controller_fault(arm)) {
    case ARM_RESULT_FEEDBACK_TIMEOUT:
        return "FEEDBACK_TIMEOUT";
    case ARM_RESULT_MOTION_TIMEOUT:
        return "MOTION_TIMEOUT";
    case ARM_RESULT_MOTOR_IO:
        return "MOTOR_IO";
    default:
        return "MOTOR_IO";
    }
}

static bool start_lift_target(uint32_t target_steps, uint32_t now_ms)
{
    return lift_controller_start_target(lift, target_steps, now_ms) ==
           LIFT_TARGET_OK;
}

void paper_runtime_tick(uint32_t now_ms)
{
    arm_result_t result;

    if (maix_ready_pending && arm_controller_state(arm) == ARM_STATE_READY) {
        char payload[64];
        maix_ready_pending = false;
        (void)snprintf(payload, sizeof(payload), "READY,%u",
                       (unsigned int)maix_arm_sequence);
        maix_send_payload(payload);
    }
    if (!task.active) {
        return;
    }
    if (arm_controller_state(arm) == ARM_STATE_FAULT) {
        finish_task(false, arm_fault_error());
        return;
    }

    switch (task.stage) {
    case PAPER_TASK_MOVING_SOURCE:
        if (arm_controller_state(arm) == ARM_STATE_READY) {
            if (!start_lift_target(LIFT_STEPPER_SAFE_BOTTOM_STEPS, now_ms)) {
                finish_task(false, "LIFT_REFERENCE_REQUIRED");
            }
            else {
                set_task_stage(PAPER_TASK_WAIT_PICK_BOTTOM);
            }
        }
        break;
    case PAPER_TASK_WAIT_PICK_BOTTOM:
        if (!lift->output_enabled && lift->endpoint == LIFT_ENDPOINT_BOTTOM) {
            bsp_magnet_set(true);
            task.deadline_ms = now_ms + PAPER_PICK_DWELL_MS;
            task.stage = PAPER_TASK_PICK_DWELL;
        }
        break;
    case PAPER_TASK_PICK_DWELL:
        if (deadline_reached(now_ms, task.deadline_ms)) {
            if (!start_lift_target(LIFT_STEPPER_TRAVEL_STEPS, now_ms)) {
                finish_task(false, "MOTOR_IO");
            }
            else {
                set_task_stage(PAPER_TASK_WAIT_LIFT_TOP);
            }
        }
        break;
    case PAPER_TASK_WAIT_LIFT_TOP:
        if (!lift->output_enabled && lift->endpoint == LIFT_ENDPOINT_TOP) {
            result = arm_controller_goto_angles(
                arm, task.target_solution.shoulder_deg,
                task.target_solution.elbow_deg, now_ms);
            if (result != ARM_RESULT_OK) {
                finish_task(false, paper_runtime_task_error(result, true));
            }
            else {
                set_task_stage(PAPER_TASK_MOVING_TARGET);
            }
        }
        break;
    case PAPER_TASK_MOVING_TARGET:
        if (arm_controller_state(arm) == ARM_STATE_READY) {
            if (!bsp_wrist_servo_set_angle_tenths(task.wrist_target_tenths)) {
                finish_task(false, "WRIST_RANGE");
            }
            else {
                task.deadline_ms = now_ms + PAPER_ROTATE_DWELL_MS;
                set_task_stage(PAPER_TASK_ROTATE_DWELL);
            }
        }
        break;
    case PAPER_TASK_ROTATE_DWELL:
        if (deadline_reached(now_ms, task.deadline_ms)) {
            if (!start_lift_target(LIFT_STEPPER_SAFE_BOTTOM_STEPS, now_ms)) {
                finish_task(false, "MOTOR_IO");
            }
            else {
                set_task_stage(PAPER_TASK_WAIT_PLACE_BOTTOM);
            }
        }
        break;
    case PAPER_TASK_WAIT_PLACE_BOTTOM:
        if (!lift->output_enabled && lift->endpoint == LIFT_ENDPOINT_BOTTOM) {
            bsp_magnet_set(false);
            task.deadline_ms = now_ms + PAPER_RELEASE_DWELL_MS;
            task.stage = PAPER_TASK_RELEASE_DWELL;
        }
        break;
    case PAPER_TASK_RELEASE_DWELL:
        if (deadline_reached(now_ms, task.deadline_ms)) {
            if (!start_lift_target(LIFT_STEPPER_TRAVEL_STEPS, now_ms)) {
                finish_task(false, "MOTOR_IO");
            }
            else {
                set_task_stage(PAPER_TASK_WAIT_RETURN_TOP);
            }
        }
        break;
    case PAPER_TASK_WAIT_RETURN_TOP:
        if (!lift->output_enabled && lift->endpoint == LIFT_ENDPOINT_TOP) {
            (void)bsp_wrist_servo_set_angle_tenths(
                WRIST_SERVO_CENTER_ANGLE_TENTHS);
            finish_task(true, NULL);
        }
        break;
    case PAPER_TASK_IDLE:
    default:
        break;
    }
}

void paper_runtime_abort(uint32_t now_ms)
{
    if (!task.active) {
        return;
    }
    lift_controller_abort(lift, now_ms);
    (void)arm_controller_stop(arm);
    finish_task(false, "MOTOR_IO");
    maix_armed = false;
    maix_ready_pending = false;
}

static void handle_maix_command(const maix_command_t *command, uint32_t now_ms)
{
    char payload[64];
    arm_result_t result;
    task_plan_result_t plan_result;

    if (command->type == MAIX_COMMAND_TASK && last_task_valid &&
        command->sequence == last_task_sequence) {
        if (last_task_success) {
            (void)snprintf(payload, sizeof(payload), "DONE,%u,OK",
                           (unsigned int)command->sequence);
            maix_send_payload(payload);
        }
        else {
            maix_send_error(command->sequence, last_task_error);
        }
        return;
    }
    if (command->type == MAIX_COMMAND_TASK && task.active) {
        if (command->sequence == task.sequence) {
            maix_send_state(command->sequence);
        }
        else {
            maix_send_error(command->sequence, "BUSY");
        }
        return;
    }

    switch (command->type) {
    case MAIX_COMMAND_ARM:
        if (!joint_calibration_valid) {
            maix_send_error(command->sequence, "CALIBRATION_REQUIRED");
            break;
        }
        maix_armed = true;
        maix_arm_sequence = command->sequence;
        (void)snprintf(payload, sizeof(payload), "ACK,%u",
                       (unsigned int)command->sequence);
        maix_send_payload(payload);
        if (arm_controller_state(arm) == ARM_STATE_DISABLED) {
            result = arm_controller_enable(arm, now_ms);
            if (result != ARM_RESULT_OK) {
                maix_send_error(command->sequence, "MOTOR_IO");
                maix_armed = false;
                break;
            }
            maix_ready_pending = true;
        }
        else if (arm_controller_state(arm) == ARM_STATE_READY) {
            (void)snprintf(payload, sizeof(payload), "READY,%u",
                           (unsigned int)command->sequence);
            maix_send_payload(payload);
        }
        else {
            maix_ready_pending = true;
        }
        break;
    case MAIX_COMMAND_DISARM:
        if (task.active) {
            maix_send_error(command->sequence, "BUSY");
            break;
        }
        maix_armed = false;
        maix_ready_pending = false;
        (void)arm_controller_disable(arm);
        (void)snprintf(payload, sizeof(payload), "ACK,%u",
                       (unsigned int)command->sequence);
        maix_send_payload(payload);
        break;
    case MAIX_COMMAND_STOP:
        if (task.active) {
            paper_runtime_abort(now_ms);
        }
        else {
            lift_controller_abort(lift, now_ms);
            (void)arm_controller_stop(arm);
            maix_armed = false;
            maix_ready_pending = false;
        }
        (void)snprintf(payload, sizeof(payload), "ACK,%u",
                       (unsigned int)command->sequence);
        maix_send_payload(payload);
        break;
    case MAIX_COMMAND_STATUS:
        maix_send_state(command->sequence);
        break;
    case MAIX_COMMAND_TASK:
        if (!maix_armed) {
            maix_send_error(command->sequence, "NOT_ARMED");
        }
        else if (!calibration.fitted || !calibration_saved) {
            maix_send_error(command->sequence, "CALIBRATION_REQUIRED");
        }
        else if (calibration_stale) {
            maix_send_error(command->sequence, "CALIBRATION_STALE");
        }
        else if (!lift->reference_valid || lift->endpoint != LIFT_ENDPOINT_TOP ||
                 lift->output_enabled) {
            maix_send_error(command->sequence, "LIFT_REFERENCE_REQUIRED");
        }
        else if (bsp_magnet_is_enabled()) {
            maix_send_error(command->sequence, "BUSY");
        }
        else if (arm_controller_state(arm) != ARM_STATE_READY) {
            maix_send_error(command->sequence, "BUSY");
        }
        else if (!paper_calibration_contains(command->source_x_mm,
                                             command->source_y_mm) ||
                 !paper_calibration_contains(command->target_x_mm,
                                             command->target_y_mm)) {
            maix_send_error(command->sequence, "OUT_OF_PAPER");
        }
        else {
            plan_result = plan_task(command->source_x_mm, command->source_y_mm,
                                    command->target_x_mm, command->target_y_mm,
                                    command->rotation_deg);
            if (plan_result != TASK_PLAN_OK) {
                maix_send_error(command->sequence,
                                plan_result == TASK_PLAN_SOURCE
                                    ? "UNREACHABLE_SOURCE"
                                    : plan_result == TASK_PLAN_TARGET
                                          ? "UNREACHABLE_TARGET"
                                          : "WRIST_RANGE");
                break;
            }
            (void)bsp_wrist_servo_set_angle_tenths(
                WRIST_SERVO_CENTER_ANGLE_TENTHS);
            result = arm_controller_goto_angles(
                arm, task.source_solution.shoulder_deg,
                task.source_solution.elbow_deg, now_ms);
            if (result != ARM_RESULT_OK) {
                maix_send_error(command->sequence,
                                paper_runtime_task_error(result, false));
                break;
            }
            task.active = true;
            task.sequence = command->sequence;
            task.stage = PAPER_TASK_MOVING_SOURCE;
            (void)snprintf(payload, sizeof(payload), "ACK,%u",
                           (unsigned int)command->sequence);
            maix_send_payload(payload);
            maix_send_state(command->sequence);
        }
        break;
    case MAIX_COMMAND_INVALID:
    default:
        maix_send_error(command->sequence, "FORMAT");
        break;
    }
}

void paper_runtime_handle_vision(uint32_t now_ms)
{
    char line[192];
    maix_command_t command;
    maix_parse_result_t result;

    while (bsp_vision_uart_take_line(line, sizeof(line))) {
        result = maix_protocol_parse(line, &command);
        if (result == MAIX_PARSE_OK) {
            handle_maix_command(&command, now_ms);
        }
        else {
            maix_send_error(0u, result == MAIX_PARSE_CRC ? "CRC" : "FORMAT");
        }
    }
}

bool paper_runtime_handle_command(const arm_command_t *command,
                                  uint32_t now_ms)
{
    arm_point_t point;
    paper_point_t paper_point;
    paper_point_t arm_point;
    paper_corner_t corner;
    paper_fit_result_t fit_result;
    paper_calibration_record_t record;
    arm_result_t arm_result;
    char response[160];
    char x[20];
    char y[20];

    if (command == NULL) {
        return false;
    }
    switch (command->type) {
    case ARM_COMMAND_PAPER_CALIBRATION_START:
        if (!joint_calibration_valid) {
            bsp_pc_write("ERR PAPER_CALIBRATION_REQUIRED\r\n");
        }
        else if (arm_controller_state(arm) != ARM_STATE_DISABLED) {
            bsp_pc_write("ERR PAPER_CALIBRATION_REQUIRES_DISABLED\r\n");
        }
        else if (!feedback_ready(now_ms)) {
            bsp_pc_write("ERR PAPER_CAPTURE_FEEDBACK\r\n");
        }
        else {
            paper_calibration_reset(&calibration);
            calibration_saved = false;
            calibration_stale = false;
            bsp_pc_write("OK PAPER_CALIBRATION_STARTED\r\n");
        }
        return true;
    case ARM_COMMAND_PAPER_CAPTURE:
        corner = command_corner(command->paper_corner);
        if (arm_controller_state(arm) != ARM_STATE_DISABLED) {
            bsp_pc_write("ERR PAPER_CALIBRATION_REQUIRES_DISABLED\r\n");
        }
        else if (!feedback_ready(now_ms)) {
            bsp_pc_write("ERR PAPER_CAPTURE_FEEDBACK\r\n");
        }
        else if (calibration.captured_mask != expected_capture_mask(corner)) {
            bsp_pc_write("ERR PAPER_CORNER_ORDER\r\n");
        }
        else {
            arm_controller_current_point(arm, &point);
            paper_point.x_mm = point.x_mm;
            paper_point.y_mm = point.y_mm;
            (void)paper_calibration_capture(&calibration, corner, paper_point);
            format_tenths(to_tenths(point.x_mm), x, sizeof(x));
            format_tenths(to_tenths(point.y_mm), y, sizeof(y));
            (void)snprintf(response, sizeof(response),
                           "PAPER CORNER NAME=%s ARM_X=%s ARM_Y=%s\r\n",
                           paper_corner_name(corner), x, y);
            bsp_pc_write(response);
            if (calibration.captured_mask == PAPER_CORNER_MASK_ALL) {
                fit_result = paper_calibration_fit(&calibration);
                if (fit_result == PAPER_FIT_OK) {
                    write_fit();
                }
                else if (fit_result == PAPER_FIT_CORNER_ORDER) {
                    bsp_pc_write("ERR PAPER_CORNER_ORDER\r\n");
                }
                else {
                    bsp_pc_write("ERR PAPER_FIT_ERROR\r\n");
                }
            }
        }
        return true;
    case ARM_COMMAND_PAPER_CALIBRATION_STATUS:
        paper_runtime_write_status();
        return true;
    case ARM_COMMAND_PAPER_CALIBRATION_SAVE:
        if (!calibration.fitted || calibration_stale) {
            bsp_pc_write("ERR PAPER_FIT_ERROR\r\n");
        }
        else {
            memset(&record, 0, sizeof(record));
            record.geometry_signature = geometry_signature();
            record.shoulder_offset_tenths = joint_shoulder_offset_tenths;
            record.elbow_offset_tenths = joint_elbow_offset_tenths;
            record.calibration = calibration;
            if (!bsp_paper_calibration_storage_save(&record)) {
                bsp_pc_write("ERR PAPER_CALIBRATION_SAVE_FAILED\r\n");
            }
            else {
                calibration_saved = true;
                bsp_pc_write("OK PAPER_CALIBRATION_SAVED\r\n");
            }
        }
        return true;
    case ARM_COMMAND_PAPER_CALIBRATION_CLEAR:
        if (!bsp_paper_calibration_storage_clear()) {
            bsp_pc_write("ERR PAPER_CALIBRATION_CLEAR_FAILED\r\n");
        }
        else {
            paper_calibration_reset(&calibration);
            calibration_saved = false;
            calibration_stale = false;
            bsp_pc_write("OK PAPER_CALIBRATION_CLEARED\r\n");
        }
        return true;
    case ARM_COMMAND_PAPER_GOTO:
        if (!calibration.fitted || !calibration_saved) {
            bsp_pc_write("ERR PAPER_CALIBRATION_REQUIRED\r\n");
        }
        else if (calibration_stale) {
            bsp_pc_write("ERR PAPER_CALIBRATION_STALE\r\n");
        }
        else if (!paper_calibration_contains(command->x_mm, command->y_mm)) {
            bsp_pc_write("ERR PAPER_OUT_OF_RANGE\r\n");
        }
        else if (!paper_calibration_transform(&calibration, command->x_mm,
                                              command->y_mm, &arm_point)) {
            bsp_pc_write("ERR PAPER_CALIBRATION_REQUIRED\r\n");
        }
        else {
            arm_result = arm_controller_goto(arm, arm_point.x_mm,
                                             arm_point.y_mm, now_ms);
            if (arm_result != ARM_RESULT_OK) {
                const char *error = paper_runtime_host_error(arm_result);
                (void)snprintf(response, sizeof(response), "ERR %s\r\n", error);
                bsp_pc_write(response);
            }
            else {
                format_tenths(to_tenths(command->x_mm), x, sizeof(x));
                format_tenths(to_tenths(command->y_mm), y, sizeof(y));
                (void)snprintf(response, sizeof(response),
                               "OK PAPER_MOVING X=%s Y=%s\r\n", x, y);
                bsp_pc_write(response);
            }
        }
        return true;
    default:
        return false;
    }
}
