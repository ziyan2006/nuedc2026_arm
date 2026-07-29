#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "arm_config.h"
#include "arm_controller.h"
#include "bsp_lift_servo.h"
#include "bsp_lift_storage.h"
#include "bsp_magnet.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "command_parser.h"
#include "f32c_protocol.h"
#include "ky_rs485_protocol.h"
#include "lift_controller.h"
#include "misc.h"
#include "stm32f10x.h"

#define MOTOR_FRAME_MAX 24u
#define WRIST_FRAME_MAX KY_RS485_MAX_FRAME_LENGTH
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

typedef enum {
    WRIST_PENDING_NONE = 0,
    WRIST_PENDING_ENABLE,
    WRIST_PENDING_DISABLE,
    WRIST_PENDING_STOP,
    WRIST_PENDING_ZERO,
    WRIST_PENDING_ANGLE,
    WRIST_PENDING_GOTO
} wrist_pending_type_t;

typedef struct {
    wrist_pending_type_t pending;
    uint32_t deadline_ms;
    bool enabled;
    bool angle_valid;
    float current_deg;
    float target_deg;
} wrist_controller_t;

static arm_controller_t controller;
static pid_pending_t pid_pending[2];
static lift_controller_t lift_controller;
static bool lift_height_set;
static float lift_height_mm;
static uint16_t lift_saved_pulse_us;
static wrist_controller_t wrist_controller;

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

static void persist_lift_target(void)
{
    const uint16_t target_pulse_us = lift_controller.target_pulse_us;

    if (target_pulse_us != lift_saved_pulse_us &&
        bsp_lift_storage_save(target_pulse_us)) {
        lift_saved_pulse_us = target_pulse_us;
    }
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

static void write_lift_status(void)
{
    char target_deg[20];
    char height[20];
    const char *height_value = "NA";
    char response[RESPONSE_MAX];

    format_tenths((int32_t)lift_controller_target_angle_tenths(&lift_controller),
                  target_deg, sizeof(target_deg));
    if (lift_height_set) {
        format_tenths(to_tenths(lift_height_mm), height, sizeof(height));
        height_value = height;
    }
    (void)snprintf(response, sizeof(response),
                   "LIFT STATUS MOTION=%s ACTIVE=%u PULSE_US=%u TARGET_DEG=%s HEIGHT_MM=%s\r\n",
                   lift_motion_name(lift_controller.motion),
                   lift_controller.output_enabled ? 1u : 0u,
                   (unsigned int)lift_controller.target_pulse_us,
                   target_deg, height_value);
    bsp_pc_write(response);
}

static void write_magnet_status(void)
{
    char response[RESPONSE_MAX];

    (void)snprintf(response, sizeof(response), "MAGNET STATUS ACTIVE=%u\r\n",
                   bsp_magnet_is_enabled() ? 1u : 0u);
    bsp_pc_write(response);
}

static const char *wrist_state_name(void)
{
    return wrist_controller.enabled ? "ENABLED" : "DISABLED";
}

static void write_wrist_status(void)
{
    char angle[20];
    char target[20];
    const char *angle_value = "NA";
    char response[RESPONSE_MAX];

    if (wrist_controller.angle_valid) {
        format_tenths(to_tenths(wrist_controller.current_deg), angle, sizeof(angle));
        angle_value = angle;
    }
    format_tenths(to_tenths(wrist_controller.target_deg), target, sizeof(target));
    (void)snprintf(response, sizeof(response),
                   "WRIST STATUS STATE=%s ANGLE_DEG=%s TARGET_DEG=%s\r\n",
                   wrist_state_name(), angle_value, target);
    bsp_pc_write(response);
}

static bool wrist_begin(wrist_pending_type_t type, const uint8_t *frame, size_t length,
                        uint32_t now_ms)
{
    if (wrist_controller.pending != WRIST_PENDING_NONE || length == 0u ||
        !bsp_wrist_send(frame, length)) {
        return false;
    }
    wrist_controller.pending = type;
    wrist_controller.deadline_ms = now_ms + ARM_WRIST_RESPONSE_TIMEOUT_MS;
    return true;
}

static bool wrist_send_simple(wrist_pending_type_t type, uint32_t now_ms)
{
    uint8_t frame[8];
    size_t length = 0u;

    switch (type) {
    case WRIST_PENDING_ENABLE:
        length = ky_rs485_build_enable(ARM_WRIST_MOTOR_ID, frame, sizeof(frame));
        break;
    case WRIST_PENDING_DISABLE:
        length = ky_rs485_build_disable(ARM_WRIST_MOTOR_ID, frame, sizeof(frame));
        break;
    case WRIST_PENDING_STOP:
        length = ky_rs485_build_stop(ARM_WRIST_MOTOR_ID, frame, sizeof(frame));
        break;
    case WRIST_PENDING_ZERO:
        length = ky_rs485_build_set_zero(ARM_WRIST_MOTOR_ID, frame, sizeof(frame));
        break;
    case WRIST_PENDING_ANGLE:
        length = ky_rs485_build_read_multi_turn_angle(ARM_WRIST_MOTOR_ID, frame,
                                                       sizeof(frame));
        break;
    default:
        return false;
    }
    return wrist_begin(type, frame, length, now_ms);
}

static bool wrist_send_goto(float target_deg, uint32_t now_ms)
{
    uint8_t frame[WRIST_FRAME_MAX];
    const int64_t target_centideg = (int64_t)lroundf(target_deg * 100.0f);
    const size_t length = ky_rs485_build_position(
        ARM_WRIST_MOTOR_ID, target_centideg, ARM_WRIST_MAX_SPEED_CENTIDEG_PER_SECOND,
        frame, sizeof(frame));

    if (!wrist_begin(WRIST_PENDING_GOTO, frame, length, now_ms)) {
        return false;
    }
    wrist_controller.target_deg = target_deg;
    return true;
}

static void handle_wrist_frames(void)
{
    uint8_t frame[WRIST_FRAME_MAX];
    size_t length;
    ky_rs485_frame_t parsed;
    int64_t angle_centideg;

    while (bsp_wrist_take_frame(frame, sizeof(frame), &length)) {
        if (!ky_rs485_parse_frame(frame, length, &parsed) ||
            parsed.motor_id != ARM_WRIST_MOTOR_ID ||
            wrist_controller.pending == WRIST_PENDING_NONE) {
            continue;
        }
        if ((wrist_controller.pending == WRIST_PENDING_ENABLE && parsed.command != 0x88u) ||
            (wrist_controller.pending == WRIST_PENDING_DISABLE && parsed.command != 0x80u) ||
            (wrist_controller.pending == WRIST_PENDING_STOP && parsed.command != 0x81u) ||
            (wrist_controller.pending == WRIST_PENDING_ZERO && parsed.command != 0x95u) ||
            (wrist_controller.pending == WRIST_PENDING_ANGLE && parsed.command != 0x92u) ||
            (wrist_controller.pending == WRIST_PENDING_GOTO && parsed.command != 0xA4u)) {
            continue;
        }
        switch (wrist_controller.pending) {
        case WRIST_PENDING_ENABLE:
            wrist_controller.enabled = true;
            bsp_pc_write("OK WRIST_ENABLED\r\n");
            break;
        case WRIST_PENDING_DISABLE:
            wrist_controller.enabled = false;
            bsp_pc_write("OK WRIST_DISABLED\r\n");
            break;
        case WRIST_PENDING_STOP:
            bsp_pc_write("OK WRIST_STOPPED\r\n");
            break;
        case WRIST_PENDING_ZERO:
            wrist_controller.current_deg = 0.0f;
            wrist_controller.target_deg = 0.0f;
            wrist_controller.angle_valid = true;
            bsp_pc_write("OK WRIST_ZEROED\r\n");
            break;
        case WRIST_PENDING_ANGLE:
            if (!ky_rs485_parse_multi_turn_angle(frame, length, &angle_centideg)) {
                bsp_pc_write("ERR WRIST_RESPONSE\r\n");
                break;
            }
            wrist_controller.current_deg = (float)angle_centideg / 100.0f;
            wrist_controller.angle_valid = true;
            break;
        case WRIST_PENDING_GOTO:
            bsp_pc_write("OK WRIST_MOVING\r\n");
            break;
        default:
            break;
        }
        wrist_controller.pending = WRIST_PENDING_NONE;
        write_wrist_status();
    }
}

static void tick_wrist_timeout(uint32_t now_ms)
{
    if (wrist_controller.pending != WRIST_PENDING_NONE &&
        (int32_t)(now_ms - wrist_controller.deadline_ms) >= 0) {
        wrist_controller.pending = WRIST_PENDING_NONE;
        bsp_pc_write("ERR WRIST_TIMEOUT\r\n");
    }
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
        lift_controller_stop(&lift_controller, now_ms);
        persist_lift_target();
        if (wrist_controller.enabled && wrist_controller.pending == WRIST_PENDING_NONE) {
            (void)wrist_send_simple(WRIST_PENDING_DISABLE, now_ms);
        }
        report_result(arm_controller_disable(&controller), "OK DISABLED\r\n");
        break;
    case ARM_COMMAND_STOP:
        lift_controller_stop(&lift_controller, now_ms);
        persist_lift_target();
        if (wrist_controller.enabled && wrist_controller.pending == WRIST_PENDING_NONE) {
            (void)wrist_send_simple(WRIST_PENDING_STOP, now_ms);
        }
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
        lift_controller_start(&lift_controller, LIFT_MOTION_UP, now_ms);
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_DOWN:
        lift_controller_start(&lift_controller, LIFT_MOTION_DOWN, now_ms);
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_STOP:
        lift_controller_stop(&lift_controller, now_ms);
        persist_lift_target();
        write_lift_status();
        break;
    case ARM_COMMAND_LIFT_STATUS:
        write_lift_status();
        break;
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
    case ARM_COMMAND_WRIST_ENABLE:
        if (wrist_send_simple(WRIST_PENDING_ENABLE, now_ms)) {
            bsp_pc_write("OK WRIST_ENABLING\r\n");
        }
        else {
            bsp_pc_write(wrist_controller.pending != WRIST_PENDING_NONE ?
                         "ERR WRIST_BUSY\r\n" : "ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_WRIST_DISABLE:
        if (wrist_send_simple(WRIST_PENDING_DISABLE, now_ms)) {
            bsp_pc_write("OK WRIST_DISABLING\r\n");
        }
        else {
            bsp_pc_write(wrist_controller.pending != WRIST_PENDING_NONE ?
                         "ERR WRIST_BUSY\r\n" : "ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_WRIST_STOP:
        if (wrist_send_simple(WRIST_PENDING_STOP, now_ms)) {
            bsp_pc_write("OK WRIST_STOPPING\r\n");
        }
        else {
            bsp_pc_write(wrist_controller.pending != WRIST_PENDING_NONE ?
                         "ERR WRIST_BUSY\r\n" : "ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_WRIST_STATUS:
        if (wrist_controller.pending == WRIST_PENDING_NONE &&
            !wrist_send_simple(WRIST_PENDING_ANGLE, now_ms)) {
            bsp_pc_write("ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_WRIST_ZERO:
        if (wrist_send_simple(WRIST_PENDING_ZERO, now_ms)) {
            bsp_pc_write("OK WRIST_ZEROING\r\n");
        }
        else {
            bsp_pc_write(wrist_controller.pending != WRIST_PENDING_NONE ?
                         "ERR WRIST_BUSY\r\n" : "ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_WRIST_GOTO:
        if (command->wrist_target_deg < ARM_WRIST_MIN_DEG ||
            command->wrist_target_deg > ARM_WRIST_MAX_DEG) {
            bsp_pc_write("ERR WRIST_ANGLE_RANGE\r\n");
        }
        else if (!wrist_controller.enabled) {
            bsp_pc_write("ERR WRIST_NOT_ENABLED\r\n");
        }
        else if (wrist_send_goto(command->wrist_target_deg, now_ms)) {
            bsp_pc_write("OK WRIST_COMMANDING\r\n");
        }
        else {
            bsp_pc_write(wrist_controller.pending != WRIST_PENDING_NONE ?
                         "ERR WRIST_BUSY\r\n" : "ERR WRIST_IO\r\n");
        }
        break;
    case ARM_COMMAND_HELP:
        bsp_pc_write("ENABLE | DISABLE | GOTO X Y | STATUS | STOP | "
                     "ZERO PREPARE | ZERO CONFIRM | PID GET JOINT | "
                     "PID SET JOINT LOOP KP|KI VALUE | "
                     "PID SAVE JOINT CONFIRM | LIFT UP|DOWN|STOP|STATUS | "
                     "LIFT HEIGHT MM | MAGNET ON|OFF|STATUS | "
                     "WRIST ENABLE|DISABLE|STOP|STATUS|ZERO|GOTO DEG | HELP\r\n");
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
    uint16_t saved_lift_pulse_us;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    bsp_time_init();
    bsp_serial_init();
    bsp_lift_servo_init();
    bsp_magnet_init();
    arm_controller_init(&controller, make_motor_port(&shoulder_motor),
                        make_motor_port(&elbow_motor), bsp_time_now_ms());
    lift_controller_init(&lift_controller, bsp_time_now_ms());
    lift_saved_pulse_us = lift_controller.target_pulse_us;
    if (bsp_lift_storage_load(&saved_lift_pulse_us)) {
        lift_controller_restore_target_pulse(&lift_controller, saved_lift_pulse_us,
                                             bsp_time_now_ms());
        lift_saved_pulse_us = lift_controller.target_pulse_us;
    }
    bsp_pc_write("ARM READY DISABLED\r\n");

    for (;;) {
        lift_motion_t lift_motion_before;

        now_ms = bsp_time_now_ms();
        handle_pc_lines(now_ms);
        handle_motor_frames(&shoulder_motor, ARM_JOINT_SHOULDER, now_ms);
        handle_motor_frames(&elbow_motor, ARM_JOINT_ELBOW, now_ms);
        handle_wrist_frames();
        tick_pid_timeouts(now_ms);
        tick_wrist_timeout(now_ms);
        before = arm_controller_state(&controller);
        if (!any_pid_operation_active()) {
            arm_controller_tick(&controller, now_ms);
        }
        lift_motion_before = lift_controller.motion;
        lift_controller_tick(&lift_controller, now_ms);
        if (lift_motion_before != LIFT_MOTION_STOPPED &&
            lift_controller.motion == LIFT_MOTION_STOPPED) {
            persist_lift_target();
        }
        bsp_lift_servo_set_pulse_us(lift_controller.output_enabled ?
                                   lift_controller.target_pulse_us : 0u);
        report_state_transition(before, arm_controller_state(&controller));
    }
}
