#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "arm_config.h"
#include "arm_controller.h"
#include "bsp_lift_stepper.h"
#include "bsp_magnet.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "command_parser.h"
#include "f32c_protocol.h"
#include "lift_controller.h"
#include "misc.h"
#include "stm32f10x.h"

#define MOTOR_FRAME_MAX 24u
#define PC_LINE_MAX 96u
#define RESPONSE_MAX 192u

typedef struct {
    bsp_motor_t bus;
    uint8_t motor_id;
    float direction;
    float zero_offset_deg;
} f32c_motor_context_t;

typedef enum {
    PID_PENDING_NONE = 0,
    PID_PENDING_GET,
    PID_PENDING_SET
} pid_pending_type_t;

typedef struct {
    pid_pending_type_t type;
    f32c_pid_field_t field;
    uint8_t expected_value;
    uint8_t verify_attempts;
    uint8_t write_address_index;
    uint32_t deadline_ms;
} pid_pending_t;

static arm_controller_t controller;
static pid_pending_t pid_pending[2];
static lift_controller_t lift_controller;
static bool lift_height_set;
static float lift_height_mm;

static f32c_motor_context_t shoulder_motor = {
    BSP_MOTOR_SHOULDER, ARM_SHOULDER_MOTOR_ID,
    ARM_SHOULDER_DIRECTION, ARM_SHOULDER_ZERO_OFFSET_DEG
};
static f32c_motor_context_t elbow_motor = {
    BSP_MOTOR_ELBOW, ARM_ELBOW_MOTOR_ID,
    ARM_ELBOW_DIRECTION, ARM_ELBOW_ZERO_OFFSET_DEG
};

static void wait_ms(uint32_t duration_ms)
{
    const uint32_t start_ms = bsp_time_now_ms();

    while ((uint32_t)(bsp_time_now_ms() - start_ms) < duration_ms) {
    }
}

static bool send_frame(f32c_motor_context_t *motor, const uint8_t *frame, size_t length)
{
    return length > 0u && bsp_motor_send(motor->bus, frame, length);
}

static bool send_frame_delayed(f32c_motor_context_t *motor, const uint8_t *frame,
                               size_t length, uint32_t delay_ms)
{
    if (!send_frame(motor, frame, length)) {
        return false;
    }
    wait_ms(delay_ms);
    return true;
}

static bool pid_operation_active(const f32c_motor_context_t *motor)
{
    return pid_pending[(unsigned int)motor->bus].type != PID_PENDING_NONE;
}

static bool any_pid_operation_active(void)
{
    return pid_pending[0].type != PID_PENDING_NONE ||
           pid_pending[1].type != PID_PENDING_NONE;
}

static bool pid_state_allowed(void)
{
    return arm_controller_pid_tuning_allowed(&controller);
}

static void refresh_feedback_deadlines(void)
{
    const uint32_t now_ms = bsp_time_now_ms();

    controller.feedback_ms[0] = now_ms;
    controller.feedback_ms[1] = now_ms;
}

static bool motor_enable(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame_delayed(motor, frame,
                              f32c_build_enable(motor->motor_id, frame, sizeof(frame)),
                              ARM_F32C_SHORT_DELAY_MS);
}

static bool motor_disable(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame(motor, frame,
                      f32c_build_disable(motor->motor_id, frame, sizeof(frame)));
}

static bool motor_set_position_mode(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame_delayed(motor, frame,
                              f32c_build_mode(motor->motor_id, 1u, frame, sizeof(frame)),
                              ARM_F32C_SHORT_DELAY_MS);
}

static bool motor_set_speed(void *context, int16_t rpm)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame_delayed(motor, frame,
                              f32c_build_speed(motor->motor_id, rpm, frame, sizeof(frame)),
                              ARM_F32C_COMMAND_DELAY_MS);
}

static bool motor_set_position(void *context, int32_t joint_angle_tenths)
{
    uint8_t frame[12];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    const float joint_angle_deg = (float)joint_angle_tenths / 10.0f;
    const float motor_angle_deg = motor->direction * joint_angle_deg +
                                  motor->zero_offset_deg;
    const int32_t motor_angle_tenths = (int32_t)lroundf(motor_angle_deg * 10.0f);
    return send_frame_delayed(motor, frame,
                              f32c_build_position(motor->motor_id, motor_angle_tenths,
                                                  frame, sizeof(frame)),
                              ARM_F32C_COMMAND_DELAY_MS);
}

static bool motor_request_angle(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;

    if (pid_operation_active(motor)) {
        return true;
    }
    return send_frame(motor, frame,
                      f32c_build_feedback_request(motor->motor_id,
                                                  F32C_FEEDBACK_TOTAL_ANGLE,
                                                  frame, sizeof(frame)));
}

static bool motor_set_zero(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame_delayed(motor, frame,
                              f32c_build_set_zero(motor->motor_id, frame, sizeof(frame)),
                              ARM_F32C_SHORT_DELAY_MS);
}

static bool motor_clear_turns(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    return send_frame_delayed(motor, frame,
                              f32c_build_clear_turns(motor->motor_id, frame, sizeof(frame)),
                              ARM_F32C_SHORT_DELAY_MS);
}

static arm_motor_port_t make_motor_port(f32c_motor_context_t *motor)
{
    arm_motor_port_t port = {
        motor,
        motor_enable,
        motor_disable,
        motor_set_position_mode,
        motor_set_speed,
        motor_set_position,
        motor_request_angle,
        motor_set_zero,
        motor_clear_turns
    };
    return port;
}

static const char *state_name(arm_state_t state)
{
    switch (state) {
    case ARM_STATE_DISABLED: return "DISABLED";
    case ARM_STATE_ENABLING: return "ENABLING";
    case ARM_STATE_READY: return "READY";
    case ARM_STATE_MOVING: return "MOVING";
    case ARM_STATE_ZERO_PENDING: return "ZERO_PENDING";
    case ARM_STATE_FAULT: return "FAULT";
    default: return "UNKNOWN";
    }
}

static const char *result_error(arm_result_t result)
{
    switch (result) {
    case ARM_RESULT_NOT_ENABLED: return "ERR NOT_ENABLED\r\n";
    case ARM_RESULT_BUSY: return "ERR BUSY\r\n";
    case ARM_RESULT_UNREACHABLE: return "ERR UNREACHABLE\r\n";
    case ARM_RESULT_JOINT_LIMIT: return "ERR JOINT_LIMIT\r\n";
    case ARM_RESULT_FEEDBACK_TIMEOUT: return "ERR FEEDBACK_TIMEOUT\r\n";
    case ARM_RESULT_MOTION_TIMEOUT: return "ERR MOTION_TIMEOUT\r\n";
    case ARM_RESULT_MOTOR_IO: return "ERR MOTOR_IO\r\n";
    default: return "ERR INVALID_STATE\r\n";
    }
}

static void format_tenths(int32_t value, char *buffer, size_t capacity)
{
    uint32_t magnitude;

    if (value < 0) {
        magnitude = (uint32_t)(-(value + 1)) + 1u;
        (void)snprintf(buffer, capacity, "-%lu.%lu",
                       (unsigned long)(magnitude / 10u),
                       (unsigned long)(magnitude % 10u));
    }
    else {
        magnitude = (uint32_t)value;
        (void)snprintf(buffer, capacity, "%lu.%lu",
                       (unsigned long)(magnitude / 10u),
                       (unsigned long)(magnitude % 10u));
    }
}

static int32_t to_tenths(float value)
{
    return (int32_t)lroundf(value * 10.0f);
}

static void write_status(void)
{
    arm_point_t point;
    char x[20];
    char y[20];
    char shoulder[20];
    char elbow[20];
    char response[RESPONSE_MAX];

    arm_controller_current_point(&controller, &point);
    format_tenths(to_tenths(point.x_mm), x, sizeof(x));
    format_tenths(to_tenths(point.y_mm), y, sizeof(y));
    format_tenths(to_tenths(controller.current_deg[0]), shoulder, sizeof(shoulder));
    format_tenths(to_tenths(controller.current_deg[1]), elbow, sizeof(elbow));
    (void)snprintf(response, sizeof(response),
                   "STATUS %s X=%s Y=%s J1=%s J2=%s FAULT=%u\r\n",
                   state_name(arm_controller_state(&controller)), x, y, shoulder, elbow,
                   (unsigned int)arm_controller_fault(&controller));
    bsp_pc_write(response);
}

static void report_result(arm_result_t result, const char *success)
{
    bsp_pc_write(result == ARM_RESULT_OK ? success : result_error(result));
}

static const char *lift_motion_name(lift_motion_t motion)
{
    switch (motion) {
    case LIFT_MOTION_UP:
        return "UP";
    case LIFT_MOTION_DOWN:
        return "DOWN";
    case LIFT_MOTION_STOPPED:
    default:
        return "STOPPED";
    }
}

static const char *lift_endpoint_name(lift_endpoint_t endpoint)
{
    switch (endpoint) {
    case LIFT_ENDPOINT_TOP:
        return "TOP";
    case LIFT_ENDPOINT_BOTTOM:
        return "BOTTOM";
    case LIFT_ENDPOINT_UNKNOWN:
    default:
        return "UNKNOWN";
    }
}

static const char *lift_start_error(lift_start_result_t result)
{
    switch (result) {
    case LIFT_START_NOT_HOMED:
        return "ERR LIFT_NOT_HOMED\r\n";
    case LIFT_START_LIMIT_ACTIVE:
        return "ERR LIFT_LIMIT_ACTIVE\r\n";
    case LIFT_START_LIMIT_FAULT:
    default:
        return "ERR LIFT_LIMIT_FAULT\r\n";
    }
}

static const char *lift_target_error(lift_target_result_t result)
{
    switch (result) {
    case LIFT_TARGET_NOT_REFERENCED:
        return "ERR LIFT_REFERENCE_REQUIRED\r\n";
    case LIFT_TARGET_BUSY:
        return "ERR LIFT_BUSY\r\n";
    case LIFT_TARGET_INVALID_TRANSITION:
        return "ERR LIFT_ENDPOINT_LOCKED\r\n";
    case LIFT_TARGET_OUT_OF_RANGE:
    default:
        return "ERR LIFT_TARGET_RANGE\r\n";
    }
}

static void write_lift_status(void)
{
    char height[20];
    const char *height_value = "NA";
    char response[RESPONSE_MAX];

    if (lift_height_set) {
        format_tenths(to_tenths(lift_height_mm), height, sizeof(height));
        height_value = height;
    }
    (void)snprintf(response, sizeof(response),
                   "LIFT STATUS MOTION=%s ACTIVE=%u LIMITS=%s REFERENCE=%s ENDPOINT=%s "
                   "POSITION_STEPS=%lu TARGET_STEPS=%lu RATE_HZ=%lu LOWER_LIMIT=%u "
                   "UPPER_LIMIT=%u HEIGHT_MM=%s\r\n",
                   lift_motion_name(lift_controller.motion),
                   lift_controller.output_enabled ? 1u : 0u,
                   lift_controller.limits_enabled ? "ENABLED" : "DISABLED",
                   lift_controller.reference_valid ? "TOP" : "NONE",
                   lift_endpoint_name(lift_controller.endpoint),
                   (unsigned long)lift_controller.position_steps,
                   (unsigned long)lift_controller.target_steps,
                   (unsigned long)lift_controller.pulse_rate_hz,
                   lift_controller.lower_limit_active ? 1u : 0u,
                   lift_controller.upper_limit_active ? 1u : 0u, height_value);
    bsp_pc_write(response);
}

static void write_magnet_status(void)
{
    char response[RESPONSE_MAX];

    (void)snprintf(response, sizeof(response), "MAGNET STATUS ACTIVE=%u\r\n",
                   bsp_magnet_is_enabled() ? 1u : 0u);
    bsp_pc_write(response);
}

static f32c_motor_context_t *command_motor(arm_command_joint_t joint)
{
    return joint == ARM_COMMAND_JOINT_SHOULDER ? &shoulder_motor : &elbow_motor;
}

static const char *command_joint_name(arm_command_joint_t joint)
{
    return joint == ARM_COMMAND_JOINT_SHOULDER ? "SHOULDER" : "ELBOW";
}

static const char *motor_joint_name(const f32c_motor_context_t *motor)
{
    return motor->bus == BSP_MOTOR_SHOULDER ? "SHOULDER" : "ELBOW";
}

static f32c_pid_field_t command_pid_field(arm_command_pid_field_t field)
{
    return (f32c_pid_field_t)field;
}

static const char *pid_field_name(f32c_pid_field_t field)
{
    static const char *const names[] = {
        "SPEED_KP", "SPEED_KI", "POSITION_KP", "POSITION_KI"
    };

    if ((unsigned int)field >= (sizeof(names) / sizeof(names[0]))) {
        return "UNKNOWN";
    }
    return names[field];
}

static uint8_t pid_parameter_value(const f32c_parameters_t *parameters,
                                   f32c_pid_field_t field)
{
    switch (field) {
    case F32C_PID_SPEED_KP:
        return parameters->speed_kp;
    case F32C_PID_SPEED_KI:
        return parameters->speed_ki;
    case F32C_PID_POSITION_KP:
        return parameters->position_kp;
    case F32C_PID_POSITION_KI:
        return parameters->position_ki;
    default:
        return 0u;
    }
}

static bool request_pid_parameters(f32c_motor_context_t *motor)
{
    uint8_t frame[8];

    return send_frame(motor, frame,
                      f32c_build_parameters_request(F32C_PARAMETER_READ_ADDRESS,
                                                     frame, sizeof(frame)));
}

static void discard_pending_motor_frame(f32c_motor_context_t *motor)
{
    uint8_t frame[MOTOR_FRAME_MAX];
    size_t length;

    while (bsp_motor_take_frame(motor->bus, frame, sizeof(frame), &length)) {
    }
}

static bool begin_pid_set(f32c_motor_context_t *motor, f32c_pid_field_t field,
                          uint8_t expected_value)
{
    pid_pending_t *pending = &pid_pending[(unsigned int)motor->bus];

    if (pending->type != PID_PENDING_NONE) {
        return false;
    }
    pending->type = PID_PENDING_SET;
    pending->field = field;
    pending->expected_value = expected_value;
    pending->verify_attempts = 1u;
    pending->write_address_index = 0u;
    pending->deadline_ms = 0u;
    return true;
}

static uint8_t pid_write_address(const f32c_motor_context_t *motor,
                                 uint8_t address_index)
{
    static const uint8_t fallback_addresses[] = {0x00u, 0xFFu};

    if (address_index == 0u) {
        return motor->motor_id;
    }
    if (address_index <= sizeof(fallback_addresses)) {
        return fallback_addresses[address_index - 1u];
    }
    return motor->motor_id;
}

static bool send_pid_write(f32c_motor_context_t *motor, pid_pending_t *pending)
{
    uint8_t frame[8];

    wait_ms(ARM_PID_BUS_QUIET_MS);
    refresh_feedback_deadlines();
    discard_pending_motor_frame(motor);
    return send_frame_delayed(
        motor, frame,
        f32c_build_pid(pid_write_address(motor, pending->write_address_index),
                       pending->field, pending->expected_value,
                       frame, sizeof(frame)),
        ARM_F32C_COMMAND_DELAY_MS);
}

static bool start_pid_read(f32c_motor_context_t *motor, pid_pending_type_t type,
                           f32c_pid_field_t field, uint8_t expected_value,
                           uint32_t now_ms)
{
    pid_pending_t *pending = &pid_pending[(unsigned int)motor->bus];

    if (pending->type != PID_PENDING_NONE) {
        return false;
    }
    pending->type = type;
    pending->field = field;
    pending->expected_value = expected_value;
    pending->verify_attempts = type == PID_PENDING_SET ? 1u : 0u;
    pending->deadline_ms = now_ms + ARM_PID_RESPONSE_TIMEOUT_MS;
    if (!request_pid_parameters(motor)) {
        pending->type = PID_PENDING_NONE;
        return false;
    }
    return true;
}

static void write_pid_parameters(const f32c_motor_context_t *motor,
                                 const f32c_parameters_t *parameters)
{
    char response[RESPONSE_MAX];

    (void)snprintf(response, sizeof(response),
                   "PID JOINT=%s SPEED_KP=%u SPEED_KI=%u "
                   "POSITION_KP=%u POSITION_KI=%u\r\n",
                   motor_joint_name(motor),
                   (unsigned int)parameters->speed_kp,
                   (unsigned int)parameters->speed_ki,
                   (unsigned int)parameters->position_kp,
                   (unsigned int)parameters->position_ki);
    bsp_pc_write(response);
}

static void handle_pid_parameters(f32c_motor_context_t *motor,
                                  const f32c_parameters_t *parameters)
{
    const uint32_t now_ms = bsp_time_now_ms();
    char response[RESPONSE_MAX];
    pid_pending_t *pending = &pid_pending[(unsigned int)motor->bus];
    const uint8_t actual_value = pid_parameter_value(parameters, pending->field);

    refresh_feedback_deadlines();
    write_pid_parameters(motor, parameters);
    if (pending->type == PID_PENDING_SET) {
        if (actual_value == pending->expected_value) {
            (void)snprintf(response, sizeof(response),
                           "OK PID_APPLIED JOINT=%s FIELD=%s VALUE=%u\r\n",
                           motor_joint_name(motor), pid_field_name(pending->field),
                           (unsigned int)actual_value);
        }
        else if (pending->verify_attempts < ARM_PID_VERIFY_MAX_ATTEMPTS) {
            ++pending->verify_attempts;
            wait_ms(ARM_PID_VERIFY_RETRY_MS);
            refresh_feedback_deadlines();
            if (request_pid_parameters(motor)) {
                pending->deadline_ms = now_ms + ARM_PID_VERIFY_RETRY_MS +
                                       ARM_PID_RESPONSE_TIMEOUT_MS;
                return;
            }
            bsp_pc_write("ERR MOTOR_IO\r\n");
            pending->type = PID_PENDING_NONE;
            return;
        }
        else if (pending->write_address_index < 2u) {
            ++pending->write_address_index;
            pending->verify_attempts = 1u;
            if (send_pid_write(motor, pending) && request_pid_parameters(motor)) {
                (void)snprintf(response, sizeof(response),
                               "OK PID_RETRYING_ADDRESS JOINT=%s ADDRESS=%u\r\n",
                               motor_joint_name(motor),
                               (unsigned int)pid_write_address(
                                   motor, pending->write_address_index));
                bsp_pc_write(response);
                pending->deadline_ms = bsp_time_now_ms() +
                                       ARM_PID_RESPONSE_TIMEOUT_MS;
                return;
            }
            bsp_pc_write("ERR MOTOR_IO\r\n");
            pending->type = PID_PENDING_NONE;
            return;
        }
        else {
            (void)snprintf(response, sizeof(response),
                           "ERR PID_VERIFY_FAILED JOINT=%s FIELD=%s "
                           "EXPECTED=%u ACTUAL=%u\r\n",
                           motor_joint_name(motor), pid_field_name(pending->field),
                           (unsigned int)pending->expected_value,
                           (unsigned int)actual_value);
        }
        bsp_pc_write(response);
    }
    pending->type = PID_PENDING_NONE;
}

static void tick_pid_timeouts(uint32_t now_ms)
{
    unsigned int index;
    char response[96];

    for (index = 0u; index < 2u; ++index) {
        if (pid_pending[index].type != PID_PENDING_NONE) {
            controller.feedback_ms[index] = now_ms;
        }
        if (pid_pending[index].type != PID_PENDING_NONE &&
            (int32_t)(now_ms - pid_pending[index].deadline_ms) >= 0) {
            (void)snprintf(response, sizeof(response),
                           "ERR PID_TIMEOUT JOINT=%s\r\n",
                           index == (unsigned int)BSP_MOTOR_SHOULDER ?
                           "SHOULDER" : "ELBOW");
            bsp_pc_write(response);
            pid_pending[index].type = PID_PENDING_NONE;
            refresh_feedback_deadlines();
        }
    }
}

static void handle_command(const arm_command_t *command, uint32_t now_ms)
{
    arm_result_t result;
    f32c_motor_context_t *motor;
    f32c_pid_field_t pid_field;
    uint8_t frame[8];
    char x[20];
    char y[20];
    char shoulder[20];
    char elbow[20];
    char response[RESPONSE_MAX];

    switch (command->type) {
    case ARM_COMMAND_ENABLE:
        report_result(arm_controller_enable(&controller, now_ms), "OK ENABLING\r\n");
        break;
    case ARM_COMMAND_DISABLE:
        lift_controller_abort(&lift_controller, now_ms);
        report_result(arm_controller_disable(&controller), "OK DISABLED\r\n");
        break;
    case ARM_COMMAND_STOP:
        lift_controller_abort(&lift_controller, now_ms);
        report_result(arm_controller_stop(&controller), "OK STOPPED\r\n");
        break;
    case ARM_COMMAND_GOTO:
        result = arm_controller_goto(&controller, command->x_mm, command->y_mm, now_ms);
        if (result != ARM_RESULT_OK) {
            bsp_pc_write(result_error(result));
            break;
        }
        format_tenths(to_tenths(command->x_mm), x, sizeof(x));
        format_tenths(to_tenths(command->y_mm), y, sizeof(y));
        format_tenths(to_tenths(controller.target_deg[0]), shoulder, sizeof(shoulder));
        format_tenths(to_tenths(controller.target_deg[1]), elbow, sizeof(elbow));
        (void)snprintf(response, sizeof(response),
                       "OK MOVING X=%s Y=%s J1=%s J2=%s\r\n",
                       x, y, shoulder, elbow);
        bsp_pc_write(response);
        break;
    case ARM_COMMAND_STATUS:
        write_status();
        break;
    case ARM_COMMAND_ZERO_PREPARE:
        report_result(arm_controller_zero_prepare(&controller, now_ms),
                      "OK ZERO_PENDING\r\n");
        break;
    case ARM_COMMAND_ZERO_CONFIRM:
        result = arm_controller_zero_confirm(&controller, now_ms);
        if (result == ARM_RESULT_OK) {
            bsp_pc_write("OK ZEROED\r\n");
        }
        else {
            bsp_pc_write(result_error(result));
        }
        break;
    case ARM_COMMAND_PID_GET:
        if (!pid_state_allowed()) {
            bsp_pc_write("ERR PID_REQUIRES_DISABLED\r\n");
            break;
        }
        motor = command_motor(command->joint);
        if (!start_pid_read(motor, PID_PENDING_GET, F32C_PID_SPEED_KP,
                            0u, now_ms)) {
            bsp_pc_write(pid_operation_active(motor) ?
                         "ERR PID_BUSY\r\n" : "ERR MOTOR_IO\r\n");
            break;
        }
        (void)snprintf(response, sizeof(response),
                       "OK PID_READING JOINT=%s\r\n",
                       command_joint_name(command->joint));
        bsp_pc_write(response);
        break;
    case ARM_COMMAND_PID_SET:
        if (!pid_state_allowed()) {
            bsp_pc_write("ERR PID_REQUIRES_DISABLED\r\n");
            break;
        }
        motor = command_motor(command->joint);
        if (pid_operation_active(motor)) {
            bsp_pc_write("ERR PID_BUSY\r\n");
            break;
        }
        pid_field = command_pid_field(command->pid_field);
        if (!begin_pid_set(motor, pid_field, command->pid_value)) {
            bsp_pc_write("ERR PID_BUSY\r\n");
            break;
        }
        if (!send_pid_write(motor,
                            &pid_pending[(unsigned int)motor->bus]) ||
            !request_pid_parameters(motor)) {
            pid_pending[(unsigned int)motor->bus].type = PID_PENDING_NONE;
            bsp_pc_write("ERR MOTOR_IO\r\n");
            break;
        }
        pid_pending[(unsigned int)motor->bus].deadline_ms =
            bsp_time_now_ms() + ARM_PID_RESPONSE_TIMEOUT_MS;
        (void)snprintf(response, sizeof(response),
                       "OK PID_VERIFYING JOINT=%s FIELD=%s VALUE=%u\r\n",
                       command_joint_name(command->joint), pid_field_name(pid_field),
                       (unsigned int)command->pid_value);
        bsp_pc_write(response);
        break;
    case ARM_COMMAND_PID_SAVE:
        if (!pid_state_allowed()) {
            bsp_pc_write("ERR PID_REQUIRES_DISABLED\r\n");
            break;
        }
        motor = command_motor(command->joint);
        if (pid_operation_active(motor)) {
            bsp_pc_write("ERR PID_BUSY\r\n");
            break;
        }
        if (!send_frame_delayed(motor, frame,
                                f32c_build_save_parameters(motor->motor_id,
                                                           frame, sizeof(frame)),
                                ARM_F32C_SHORT_DELAY_MS)) {
            bsp_pc_write("ERR MOTOR_IO\r\n");
            break;
        }
        (void)snprintf(response, sizeof(response),
                       "OK PID_SAVED JOINT=%s\r\n",
                       command_joint_name(command->joint));
        bsp_pc_write(response);
        break;
    case ARM_COMMAND_LIFT_UP:
    {
        if (!lift_controller.limits_enabled && lift_controller.reference_valid) {
            bsp_pc_write("ERR LIFT_AUTO_TARGET_REQUIRED\r\n");
            write_lift_status();
            break;
        }
        const lift_start_result_t lift_result = lift_controller_start(
            &lift_controller, LIFT_MOTION_UP, bsp_lift_stepper_lower_limit_active(),
            bsp_lift_stepper_upper_limit_active(), now_ms);

        if (lift_result != LIFT_START_OK) {
            bsp_pc_write(lift_start_error(lift_result));
        }
        write_lift_status();
        break;
    }
    case ARM_COMMAND_LIFT_DOWN:
    {
        if (!lift_controller.limits_enabled && lift_controller.reference_valid) {
            bsp_pc_write("ERR LIFT_AUTO_TARGET_REQUIRED\r\n");
            write_lift_status();
            break;
        }
        const lift_start_result_t lift_result = lift_controller_start(
            &lift_controller, LIFT_MOTION_DOWN, bsp_lift_stepper_lower_limit_active(),
            bsp_lift_stepper_upper_limit_active(), now_ms);

        if (lift_result != LIFT_START_OK) {
            bsp_pc_write(lift_start_error(lift_result));
        }
        write_lift_status();
        break;
    }
    case ARM_COMMAND_LIFT_HOME:
        if (!lift_controller.limits_enabled) {
            bsp_pc_write("ERR LIFT_LIMITS_DISABLED\r\n");
        }
        else if (bsp_lift_stepper_lower_limit_active()) {
            lift_controller_tick(&lift_controller, now_ms, true,
                                 bsp_lift_stepper_upper_limit_active());
            bsp_pc_write("OK LIFT_HOMED\r\n");
        }
        else {
            const lift_start_result_t lift_result = lift_controller_start(
                &lift_controller, LIFT_MOTION_DOWN,
                bsp_lift_stepper_lower_limit_active(),
                bsp_lift_stepper_upper_limit_active(), now_ms);

            if (lift_result == LIFT_START_OK) {
                bsp_pc_write("OK LIFT_HOMING\r\n");
            }
            else {
                bsp_pc_write(lift_start_error(lift_result));
            }
        }
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_STOP:
        lift_controller_abort(&lift_controller, now_ms);
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_STATUS:
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_REFERENCE_TOP:
        if (lift_controller.output_enabled) {
            bsp_pc_write("ERR LIFT_BUSY\r\n");
        }
        else if (lift_controller.reference_valid) {
            bsp_pc_write("ERR LIFT_REFERENCE_ALREADY_SET\r\n");
        }
        else {
            lift_controller_set_top_reference(&lift_controller, now_ms);
            bsp_pc_write("OK LIFT_REFERENCE_TOP\r\n");
        }
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_GO_TOP:
    {
        const lift_target_result_t lift_result = lift_controller_start_target(
            &lift_controller, LIFT_STEPPER_TRAVEL_STEPS, now_ms);

        if (lift_result == LIFT_TARGET_OK) {
            bsp_pc_write("OK LIFT_MOVING TARGET=TOP\r\n");
        }
        else {
            bsp_pc_write(lift_target_error(lift_result));
        }
        write_lift_status();
        break;
    }
    case ARM_COMMAND_LIFT_GO_BOTTOM:
    {
        const lift_target_result_t lift_result = lift_controller_start_target(
            &lift_controller, LIFT_STEPPER_SAFE_BOTTOM_STEPS, now_ms);

        if (lift_result == LIFT_TARGET_OK) {
            bsp_pc_write("OK LIFT_MOVING TARGET=BOTTOM\r\n");
        }
        else {
            bsp_pc_write(lift_target_error(lift_result));
        }
        write_lift_status();
        break;
    }
    case ARM_COMMAND_LIFT_HEIGHT:
        if (command->lift_height_mm < 0.0f) {
            bsp_pc_write("ERR LIFT_INVALID_HEIGHT\r\n");
            break;
        }
        lift_height_mm = command->lift_height_mm;
        lift_height_set = true;
        write_lift_status();
        break;
    case ARM_COMMAND_MAGNET_ON:
        bsp_magnet_set(true);
        write_magnet_status();
        break;
    case ARM_COMMAND_MAGNET_OFF:
        bsp_magnet_set(false);
        write_magnet_status();
        break;
    case ARM_COMMAND_MAGNET_STATUS:
        write_magnet_status();
        break;
    case ARM_COMMAND_HELP:
        bsp_pc_write("ENABLE | DISABLE | GOTO X Y | STATUS | STOP | "
                     "ZERO PREPARE | ZERO CONFIRM | PID GET JOINT | "
                     "PID SET JOINT LOOP KP|KI VALUE | "
                     "PID SAVE JOINT CONFIRM | LIFT REFERENCE TOP | LIFT GO TOP|BOTTOM | "
                     "LIFT UP|DOWN|HOME|STOP|STATUS | "
                     "LIFT HEIGHT MM | MAGNET ON|OFF|STATUS | HELP\r\n");
        break;
    default:
        bsp_pc_write("ERR INVALID_COMMAND\r\n");
        break;
    }
}

static void handle_pc_lines(uint32_t now_ms)
{
    char line[PC_LINE_MAX];
    arm_command_t command;

    while (bsp_pc_take_line(line, sizeof(line))) {
        if (command_parse(line, &command)) {
            handle_command(&command, now_ms);
        }
        else {
            bsp_pc_write("ERR INVALID_COMMAND\r\n");
        }
    }
}

static void handle_motor_frames(f32c_motor_context_t *motor,
                                arm_joint_t joint, uint32_t now_ms)
{
    uint8_t frame[MOTOR_FRAME_MAX];
    size_t length;
    f32c_feedback_t feedback;
    f32c_parameters_t parameters;

    while (bsp_motor_take_frame(motor->bus, frame, sizeof(frame), &length)) {
        if (f32c_parse_parameters(frame, length, &parameters) &&
            parameters.motor_id == motor->motor_id && pid_operation_active(motor)) {
            handle_pid_parameters(motor, &parameters);
        }
        else if (f32c_parse_feedback(frame, length, &feedback) &&
            feedback.motor_id == motor->motor_id &&
            feedback.type == F32C_FEEDBACK_TOTAL_ANGLE) {
            const float motor_angle_deg = (float)feedback.value / 10.0f;
            const float joint_angle_deg = motor->direction *
                (motor_angle_deg - motor->zero_offset_deg);
            arm_controller_on_angle(&controller, joint, joint_angle_deg, now_ms);
        }
    }
}

static void report_state_transition(arm_state_t before, arm_state_t after)
{
    if (before == after) {
        return;
    }
    if (after == ARM_STATE_READY && before == ARM_STATE_MOVING) {
        if (arm_controller_motion_completion(&controller) ==
            ARM_MOTION_COMPLETION_SETTLED_WITH_ERROR) {
            bsp_pc_write("WARN SETTLED_WITH_ERROR\r\n");
        }
        else {
            bsp_pc_write("OK REACHED\r\n");
        }
    }
    else if (after == ARM_STATE_READY && before == ARM_STATE_ENABLING) {
        bsp_pc_write("OK ENABLED\r\n");
    }
    else if (after == ARM_STATE_FAULT) {
        bsp_pc_write(result_error(arm_controller_fault(&controller)));
    }
}

int main(void)
{
    uint32_t now_ms;
    arm_state_t before;
    bool lift_was_active;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    bsp_time_init();
    bsp_serial_init();
    bsp_lift_stepper_init();
    bsp_magnet_init();
    arm_controller_init(&controller, make_motor_port(&shoulder_motor),
                        make_motor_port(&elbow_motor), bsp_time_now_ms());
    lift_controller_init(&lift_controller, bsp_time_now_ms(),
                         LIFT_STEPPER_LIMITS_ENABLED != 0u);
    bsp_pc_write("ARM READY DISABLED\r\n");

    for (;;) {
        now_ms = bsp_time_now_ms();
        handle_pc_lines(now_ms);
        handle_motor_frames(&shoulder_motor, ARM_JOINT_SHOULDER, now_ms);
        handle_motor_frames(&elbow_motor, ARM_JOINT_ELBOW, now_ms);
        tick_pid_timeouts(now_ms);
        before = arm_controller_state(&controller);
        if (!any_pid_operation_active()) {
            arm_controller_tick(&controller, now_ms);
        }
        lift_was_active = lift_controller.output_enabled;
        lift_controller_tick(&lift_controller, now_ms,
                             bsp_lift_stepper_lower_limit_active(),
                             bsp_lift_stepper_upper_limit_active());
        bsp_lift_stepper_set_motion(lift_controller.output_enabled,
                                    lift_controller.motion == LIFT_MOTION_UP,
                                    lift_controller.pulse_rate_hz);
        if (lift_was_active && !lift_controller.output_enabled) {
            write_lift_status();
        }
        report_state_transition(before, arm_controller_state(&controller));
    }
}
