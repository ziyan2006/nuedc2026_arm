#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "arm_config.h"
#include "arm_controller.h"
#include "arm_kinematics.h"
#include "bsp_arm_calibration_storage.h"
#include "bsp_can.h"
#include "bsp_lift_stepper.h"
#include "bsp_magnet.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "bsp_vision_uart.h"
#include "bsp_wrist_servo.h"
#include "dual_motor_smoke_test.h"
#include "command_parser.h"
#include "f32c_protocol.h"
#include "lift_controller.h"
#include "ms4005_can_protocol.h"
#include "paper_runtime.h"
#include "rmds_protocol.h"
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
    float total_angle_deg;
    float mechanical_angle_deg;
    uint32_t mechanical_angle_ms;
    bool total_angle_valid;
    bool mechanical_angle_valid;
    f32c_feedback_type_t next_feedback_type;
} f32c_motor_context_t;

typedef struct {
    bsp_motor_t bus;
    uint8_t motor_id;
    float direction;
    float zero_offset_deg;
    float total_angle_deg;
    float mechanical_angle_deg;
    uint32_t mechanical_angle_ms;
    bool total_angle_valid;
    bool mechanical_angle_valid;
    uint32_t max_speed_centidegps;
    uint8_t feedback_request_count;
    int8_t temperature_c;
    uint16_t bus_voltage_decivolts;
    uint8_t error_state;
} rmds_motor_context_t;

typedef struct {
    uint8_t motor_id;
    float direction;
    float zero_offset_deg;
    float total_angle_deg;
    float mechanical_angle_deg;
    uint32_t mechanical_angle_ms;
    bool total_angle_valid;
    bool mechanical_angle_valid;
    uint16_t max_speed_dps;
    uint8_t feedback_request_count;
    int8_t temperature_c;
    int16_t bus_voltage_centivolts;
    int16_t bus_current_centiamps;
    uint8_t motor_state;
    uint8_t error_state;
} ms4005_motor_context_t;

typedef enum {
    ARM_CALIBRATION_NONE = 0,
    ARM_CALIBRATION_TEMPORARY,
    ARM_CALIBRATION_SAVED
} arm_calibration_state_t;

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
static arm_calibration_state_t calibration_state;

static rmds_motor_context_t shoulder_motor = {
    .bus = BSP_MOTOR_SHOULDER,
    .motor_id = ARM_SHOULDER_MOTOR_ID,
    .direction = ARM_SHOULDER_DIRECTION,
    .zero_offset_deg = ARM_SHOULDER_ZERO_OFFSET_DEG,
    .max_speed_centidegps = 3000u
};
static ms4005_motor_context_t elbow_motor = {
    .motor_id = ARM_ELBOW_MOTOR_ID,
    .direction = ARM_ELBOW_DIRECTION,
    .zero_offset_deg = ARM_ELBOW_ZERO_OFFSET_DEG,
    .max_speed_dps = 30u
};

static void wait_ms(uint32_t duration_ms)
{
    const uint32_t start_ms = bsp_time_now_ms();

    while ((uint32_t)(bsp_time_now_ms() - start_ms) < duration_ms) {
    }
}

static float normalize_degrees(float value)
{
    while (value < 0.0f) {
        value += 360.0f;
    }
    while (value >= 360.0f) {
        value -= 360.0f;
    }
    return value;
}

static float shortest_angle_delta(float target_deg, float current_deg)
{
    float delta = normalize_degrees(target_deg) - normalize_degrees(current_deg);

    while (delta > 180.0f) {
        delta -= 360.0f;
    }
    while (delta < -180.0f) {
        delta += 360.0f;
    }
    return delta;
}

static float joint_angle_from_motor(arm_joint_t joint, float mechanical_deg,
                                    float zero_offset_deg, float direction)
{
    return arm_joint_angle_from_mechanical(
        mechanical_deg, zero_offset_deg, direction,
        joint == ARM_JOINT_SHOULDER ? ARM_SHOULDER_MIN_DEG : ARM_ELBOW_MIN_DEG,
        joint == ARM_JOINT_SHOULDER ? ARM_SHOULDER_MAX_DEG : ARM_ELBOW_MAX_DEG);
}

static const char *calibration_name(arm_calibration_state_t state)
{
    switch (state) {
    case ARM_CALIBRATION_TEMPORARY:
        return "TEMPORARY";
    case ARM_CALIBRATION_SAVED:
        return "SAVED";
    case ARM_CALIBRATION_NONE:
    default:
        return "NONE";
    }
}

static bool calibration_feedback_ready(uint32_t now_ms)
{
    return shoulder_motor.mechanical_angle_valid && elbow_motor.mechanical_angle_valid &&
           (uint32_t)(now_ms - shoulder_motor.mechanical_angle_ms) <=
               ARM_FEEDBACK_TIMEOUT_MS &&
           (uint32_t)(now_ms - elbow_motor.mechanical_angle_ms) <=
               ARM_FEEDBACK_TIMEOUT_MS;
}

static void apply_calibration_offsets(int16_t shoulder_offset_tenths,
                                      int16_t elbow_offset_tenths,
                                      arm_calibration_state_t state)
{
    shoulder_motor.zero_offset_deg = (float)shoulder_offset_tenths / 10.0f;
    elbow_motor.zero_offset_deg = (float)elbow_offset_tenths / 10.0f;
    calibration_state = state;
    paper_runtime_update_joint_calibration(
        state != ARM_CALIBRATION_NONE, shoulder_offset_tenths,
        elbow_offset_tenths);
}

static bool capture_temporary_calibration(uint32_t now_ms)
{
    int16_t shoulder_offset_tenths;
    int16_t elbow_offset_tenths;

    if (arm_controller_state(&controller) != ARM_STATE_DISABLED ||
        !calibration_feedback_ready(now_ms)) {
        return false;
    }
    shoulder_offset_tenths = (int16_t)lroundf(
        normalize_degrees(shoulder_motor.mechanical_angle_deg) * 10.0f);
    elbow_offset_tenths = (int16_t)lroundf(
        normalize_degrees(elbow_motor.mechanical_angle_deg) * 10.0f);
    apply_calibration_offsets(shoulder_offset_tenths, elbow_offset_tenths,
                              ARM_CALIBRATION_TEMPORARY);
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, now_ms);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 0.0f, now_ms);
    return true;
}

static bool save_temporary_calibration(void)
{
    const int16_t shoulder_offset_tenths =
        (int16_t)lroundf(shoulder_motor.zero_offset_deg * 10.0f);
    const int16_t elbow_offset_tenths =
        (int16_t)lroundf(elbow_motor.zero_offset_deg * 10.0f);

    if (calibration_state != ARM_CALIBRATION_TEMPORARY ||
        !bsp_arm_calibration_storage_save(shoulder_offset_tenths,
                                          elbow_offset_tenths)) {
        return false;
    }
    calibration_state = ARM_CALIBRATION_SAVED;
    return true;
}

static void load_saved_calibration(void)
{
    int16_t shoulder_offset_tenths;
    int16_t elbow_offset_tenths;

    if (bsp_arm_calibration_storage_load(&shoulder_offset_tenths,
                                         &elbow_offset_tenths)) {
        apply_calibration_offsets(shoulder_offset_tenths, elbow_offset_tenths,
                                  ARM_CALIBRATION_SAVED);
    }
    else {
        calibration_state = ARM_CALIBRATION_NONE;
    }
}

static bool send_frame(f32c_motor_context_t *motor, const uint8_t *frame, size_t length)
{
    return length > 0u && bsp_motor_send(motor->bus, frame, length);
}

static bool send_rmds_frame(rmds_motor_context_t *motor,
                            const uint8_t *frame, size_t length)
{
    return length > 0u && bsp_motor_send(motor->bus, frame, length);
}

static bool send_ms4005_frame(ms4005_motor_context_t *motor,
                              const uint8_t *frame)
{
    const uint16_t standard_id = ms4005_can_standard_id(motor->motor_id);

    return standard_id != 0u && frame != NULL &&
           bsp_can_send(standard_id, frame);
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

    motor->next_feedback_type = F32C_FEEDBACK_TOTAL_ANGLE;
    return send_frame_delayed(motor, frame,
                              f32c_build_enable(motor->motor_id, frame, sizeof(frame)),
                              ARM_F32C_SHORT_DELAY_MS);
}

static bool motor_disable(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;

    motor->next_feedback_type = F32C_FEEDBACK_MECHANICAL_ANGLE;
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
    const float target_mechanical_deg = normalize_degrees(
        motor->direction * joint_angle_deg + motor->zero_offset_deg);
    float target_total_deg;
    int32_t motor_angle_tenths;

    if (!motor->total_angle_valid || !motor->mechanical_angle_valid) {
        return false;
    }
    target_total_deg = motor->total_angle_deg + motor->direction *
        shortest_angle_delta(target_mechanical_deg, motor->mechanical_angle_deg);
    motor_angle_tenths = (int32_t)lroundf(target_total_deg * 10.0f);
    return send_frame_delayed(motor, frame,
                              f32c_build_position(motor->motor_id, motor_angle_tenths,
                                                  frame, sizeof(frame)),
                              ARM_F32C_COMMAND_DELAY_MS);
}

static bool motor_request_angle(void *context)
{
    uint8_t frame[8];
    f32c_motor_context_t *motor = (f32c_motor_context_t *)context;
    const f32c_feedback_type_t requested_type = motor->next_feedback_type;

    if (pid_operation_active(motor)) {
        return true;
    }
    if (!send_frame(motor, frame,
                    f32c_build_feedback_request(motor->motor_id, requested_type,
                                                 frame, sizeof(frame)))) {
        return false;
    }
    motor->next_feedback_type = f32c_next_angle_feedback_type(requested_type);
    return true;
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

static bool rmds_motor_enable(void *context)
{
    rmds_motor_context_t *motor = (rmds_motor_context_t *)context;

    motor->feedback_request_count = 0u;
    return true;
}

static bool rmds_motor_disable(void *context)
{
    uint8_t frame[8];
    rmds_motor_context_t *motor = (rmds_motor_context_t *)context;

    return send_rmds_frame(motor, frame,
                           rmds_build_simple(motor->motor_id,
                                             RMDS_COMMAND_MOTOR_STOP,
                                             frame, sizeof(frame)));
}

static bool rmds_motor_set_position_mode(void *context)
{
    (void)context;
    return true;
}

static bool rmds_motor_set_speed(void *context, int16_t rpm)
{
    rmds_motor_context_t *motor = (rmds_motor_context_t *)context;
    const uint32_t absolute_rpm = rpm < 0 ? (uint32_t)(-(int32_t)rpm) :
                                             (uint32_t)rpm;

    motor->max_speed_centidegps = absolute_rpm * 600u;
    return motor->max_speed_centidegps > 0u;
}

static bool rmds_motor_set_position(void *context, int32_t joint_angle_tenths)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];
    rmds_motor_context_t *motor = (rmds_motor_context_t *)context;
    const float joint_angle_deg = (float)joint_angle_tenths / 10.0f;
    const float target_mechanical_deg = normalize_degrees(
        motor->direction * joint_angle_deg + motor->zero_offset_deg);
    const float motor_delta_deg = shortest_angle_delta(
        target_mechanical_deg, motor->mechanical_angle_deg);
    uint32_t target_centideg;
    uint8_t direction;

    if (!motor->mechanical_angle_valid ||
        motor->max_speed_centidegps == 0u) {
        return false;
    }
    target_centideg = (uint32_t)lroundf(target_mechanical_deg * 100.0f) % 36000u;
    direction = motor_delta_deg >= 0.0f ? ARM_RMDS_POSITIVE_DIRECTION_CODE :
                                        (uint8_t)(1u - ARM_RMDS_POSITIVE_DIRECTION_CODE);
    return send_rmds_frame(
        motor, frame,
        rmds_build_single_turn_position(
            motor->motor_id, (uint16_t)target_centideg,
            motor->max_speed_centidegps, direction, frame, sizeof(frame)));
}

static bool rmds_motor_request_angle(void *context)
{
    uint8_t frame[8];
    rmds_motor_context_t *motor = (rmds_motor_context_t *)context;
    rmds_command_t command = RMDS_COMMAND_READ_MULTI_TURN_ANGLE;

    ++motor->feedback_request_count;
    if (motor->feedback_request_count >= ARM_MOTOR_STATUS_REQUEST_DIVIDER) {
        motor->feedback_request_count = 0u;
        command = RMDS_COMMAND_READ_STATUS_1;
    }

    return send_rmds_frame(motor, frame,
                           rmds_build_simple(motor->motor_id, command,
                                             frame, sizeof(frame)));
}

static bool rmds_motor_request_diagnostic(rmds_motor_context_t *motor,
                                          rmds_command_t command)
{
    uint8_t frame[8];

    return motor != NULL && send_rmds_frame(
        motor, frame,
        rmds_build_simple(motor->motor_id, command, frame, sizeof(frame)));
}

static bool rmds_motor_set_pid(rmds_motor_context_t *motor,
                               rmds_command_t command,
                               const uint8_t *values)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];

    return motor != NULL && values != NULL && send_rmds_frame(
        motor, frame,
        rmds_build_pid_write(motor->motor_id, command,
                             values[0], values[1], values[2], values[3],
                             values[4], values[5], frame, sizeof(frame)));
}

static bool rmds_motor_set_zero(void *context)
{
    (void)context;
    return true;
}

static bool rmds_motor_clear_turns(void *context)
{
    (void)context;
    return true;
}

static arm_motor_port_t make_rmds_motor_port(rmds_motor_context_t *motor)
{
    arm_motor_port_t port = {
        motor,
        rmds_motor_enable,
        rmds_motor_disable,
        rmds_motor_set_position_mode,
        rmds_motor_set_speed,
        rmds_motor_set_position,
        rmds_motor_request_angle,
        rmds_motor_set_zero,
        rmds_motor_clear_turns
    };
    return port;
}

static bool ms4005_motor_enable(void *context)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];
    ms4005_motor_context_t *motor = (ms4005_motor_context_t *)context;

    motor->feedback_request_count = 0u;
    return ms4005_can_build_simple(MS4005_CAN_COMMAND_MOTOR_RUN,
                                    frame, sizeof(frame)) &&
           send_ms4005_frame(motor, frame);
}

static bool ms4005_motor_disable(void *context)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];
    ms4005_motor_context_t *motor = (ms4005_motor_context_t *)context;

    return ms4005_can_build_simple(MS4005_CAN_COMMAND_MOTOR_OFF,
                                    frame, sizeof(frame)) &&
           send_ms4005_frame(motor, frame);
}

static bool ms4005_motor_set_position_mode(void *context)
{
    (void)context;
    return true;
}

static bool ms4005_motor_set_speed(void *context, int16_t rpm)
{
    ms4005_motor_context_t *motor = (ms4005_motor_context_t *)context;
    const uint32_t absolute_rpm = rpm < 0 ? (uint32_t)(-(int32_t)rpm) :
                                             (uint32_t)rpm;
    const uint32_t speed_dps = absolute_rpm * 6u;

    if (speed_dps == 0u || speed_dps > UINT16_MAX) {
        return false;
    }
    motor->max_speed_dps = (uint16_t)speed_dps;
    return true;
}

static bool ms4005_motor_set_position(void *context,
                                      int32_t joint_angle_tenths)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];
    ms4005_motor_context_t *motor = (ms4005_motor_context_t *)context;
    const float joint_angle_deg = (float)joint_angle_tenths / 10.0f;
    const float target_mechanical_deg = normalize_degrees(
        motor->direction * joint_angle_deg + motor->zero_offset_deg);
    const float target_total_deg = motor->total_angle_deg +
        shortest_angle_delta(target_mechanical_deg,
                             motor->mechanical_angle_deg);
    const int32_t target_centideg =
        (int32_t)lroundf(target_total_deg * 100.0f);

    return motor->total_angle_valid && motor->mechanical_angle_valid &&
           motor->max_speed_dps > 0u &&
           ms4005_can_build_multi_turn_position(
               motor->max_speed_dps, target_centideg,
               frame, sizeof(frame)) &&
           send_ms4005_frame(motor, frame);
}

static bool ms4005_motor_request_angle(void *context)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];
    ms4005_motor_context_t *motor = (ms4005_motor_context_t *)context;
    ms4005_can_command_t command =
        MS4005_CAN_COMMAND_READ_MULTI_TURN_ANGLE;

    ++motor->feedback_request_count;
    if (motor->feedback_request_count >= ARM_MOTOR_STATUS_REQUEST_DIVIDER) {
        motor->feedback_request_count = 0u;
        command = MS4005_CAN_COMMAND_READ_STATUS_1;
    }
    return ms4005_can_build_simple(command, frame, sizeof(frame)) &&
           send_ms4005_frame(motor, frame);
}

static bool ms4005_motor_set_zero(void *context)
{
    (void)context;
    return true;
}

static bool ms4005_motor_clear_turns(void *context)
{
    (void)context;
    return true;
}

static arm_motor_port_t make_ms4005_motor_port(ms4005_motor_context_t *motor)
{
    arm_motor_port_t port = {
        motor,
        ms4005_motor_enable,
        ms4005_motor_disable,
        ms4005_motor_set_position_mode,
        ms4005_motor_set_speed,
        ms4005_motor_set_position,
        ms4005_motor_request_angle,
        ms4005_motor_set_zero,
        ms4005_motor_clear_turns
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

static void write_motor_status(void)
{
    const uint32_t now_ms = bsp_time_now_ms();
    const bool shoulder_online = shoulder_motor.mechanical_angle_valid &&
        (uint32_t)(now_ms - shoulder_motor.mechanical_angle_ms) <=
            ARM_FEEDBACK_TIMEOUT_MS;
    const bool elbow_online = elbow_motor.mechanical_angle_valid &&
        (uint32_t)(now_ms - elbow_motor.mechanical_angle_ms) <=
            ARM_FEEDBACK_TIMEOUT_MS;
    char shoulder_angle[20];
    char elbow_angle[20];
    char response[256];

    format_tenths(to_tenths(shoulder_motor.mechanical_angle_deg),
                  shoulder_angle, sizeof(shoulder_angle));
    format_tenths(to_tenths(elbow_motor.mechanical_angle_deg),
                  elbow_angle, sizeof(elbow_angle));
    (void)snprintf(response, sizeof(response),
                   "MOTOR STATUS S_TYPE=RMD-S-5005 S_BUS=RS485 S_ONLINE=%u "
                   "S_ANGLE=%s S_ERR=%u E_TYPE=MS4005V3 E_BUS=CAN "
                   "E_ONLINE=%u E_ANGLE=%s E_ERR=%u\r\n",
                   shoulder_online ? 1u : 0u, shoulder_angle,
                   (unsigned int)shoulder_motor.error_state,
                   elbow_online ? 1u : 0u, elbow_angle,
                   (unsigned int)elbow_motor.error_state);
    bsp_pc_write(response);
}

static void write_wrist_status(void)
{
    char angle[20];
    char response[96];

    format_tenths(bsp_wrist_servo_angle_tenths(), angle, sizeof(angle));
    (void)snprintf(response, sizeof(response),
                   "WRIST STATUS ANGLE=%s PULSE_US=%u HOLDING=1\r\n",
                   angle, (unsigned int)bsp_wrist_servo_pulse_us());
    bsp_pc_write(response);
}

static void write_status(void)
{
    arm_point_t point;
    char x[20];
    char y[20];
    char shoulder[20];
    char elbow[20];
    char shoulder_raw[20];
    char elbow_raw[20];
    char response[256];

    arm_controller_current_point(&controller, &point);
    format_tenths(to_tenths(point.x_mm), x, sizeof(x));
    format_tenths(to_tenths(point.y_mm), y, sizeof(y));
    format_tenths(to_tenths(controller.current_deg[0]), shoulder, sizeof(shoulder));
    format_tenths(to_tenths(controller.current_deg[1]), elbow, sizeof(elbow));
    format_tenths(to_tenths(shoulder_motor.mechanical_angle_deg), shoulder_raw,
                  sizeof(shoulder_raw));
    format_tenths(to_tenths(elbow_motor.mechanical_angle_deg), elbow_raw,
                  sizeof(elbow_raw));
    (void)snprintf(response, sizeof(response),
                    "STATUS %s CALIBRATION=%s X=%s Y=%s J1=%s J2=%s FAULT=%u "
                    "RAW_J1_VALID=%u RAW_J1=%s RAW_J2_VALID=%u RAW_J2=%s\r\n",
                    state_name(arm_controller_state(&controller)),
                    calibration_name(calibration_state), x, y, shoulder, elbow,
                    (unsigned int)arm_controller_fault(&controller),
                    shoulder_motor.mechanical_angle_valid ? 1u : 0u, shoulder_raw,
                    elbow_motor.mechanical_angle_valid ? 1u : 0u, elbow_raw);
    bsp_pc_write(response);
    write_motor_status();
    write_wrist_status();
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
    (void)joint;
    return NULL;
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
    char x[20];
    char y[20];
    char shoulder[20];
    char elbow[20];
    char response[RESPONSE_MAX];

    if (paper_runtime_handle_command(command, now_ms)) {
        return;
    }

    switch (command->type) {
    case ARM_COMMAND_ENABLE:
        if (calibration_state == ARM_CALIBRATION_NONE) {
            bsp_pc_write("ERR CALIBRATION_REQUIRED\r\n");
        }
        else {
            report_result(arm_controller_enable(&controller, now_ms), "OK ENABLING\r\n");
        }
        break;
    case ARM_COMMAND_DISABLE:
        paper_runtime_abort(now_ms);
        lift_controller_abort(&lift_controller, now_ms);
        report_result(arm_controller_disable(&controller), "OK DISABLED\r\n");
        break;
    case ARM_COMMAND_STOP:
        paper_runtime_abort(now_ms);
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
        if (result == ARM_RESULT_OK && capture_temporary_calibration(now_ms)) {
            bsp_pc_write("OK CALIBRATION_TEMPORARY\r\n");
        }
        else if (result == ARM_RESULT_OK) {
            bsp_pc_write("ERR CALIBRATION_FEEDBACK_REQUIRED\r\n");
        }
        else {
            bsp_pc_write(result_error(result));
        }
        break;
    case ARM_COMMAND_ZERO_TEMPORARY:
        if (arm_controller_state(&controller) != ARM_STATE_DISABLED) {
            bsp_pc_write("ERR CALIBRATION_REQUIRES_DISABLED\r\n");
        }
        else if (!capture_temporary_calibration(now_ms)) {
            bsp_pc_write("ERR CALIBRATION_FEEDBACK_REQUIRED\r\n");
        }
        else {
            bsp_pc_write("OK CALIBRATION_TEMPORARY\r\n");
        }
        write_status();
        break;
    case ARM_COMMAND_ZERO_SAVE:
        if (calibration_state != ARM_CALIBRATION_TEMPORARY) {
            bsp_pc_write("ERR CALIBRATION_TEMPORARY_REQUIRED\r\n");
        }
        else if (!save_temporary_calibration()) {
            bsp_pc_write("ERR CALIBRATION_SAVE_FAILED\r\n");
        }
        else {
            bsp_pc_write("OK CALIBRATION_SAVED\r\n");
        }
        write_status();
        break;
    case ARM_COMMAND_PID_GET:
        bsp_pc_write("ERR PID_UNSUPPORTED\r\n");
        break;
    case ARM_COMMAND_PID_SET:
        bsp_pc_write("ERR PID_UNSUPPORTED\r\n");
        break;
    case ARM_COMMAND_PID_SAVE:
        bsp_pc_write("ERR PID_UNSUPPORTED\r\n");
        break;
    case ARM_COMMAND_MOTOR_DIAG_SHOULDER_PID:
        if (rmds_motor_request_diagnostic(&shoulder_motor,
                                          RMDS_COMMAND_READ_PID)) {
            bsp_pc_write("OK RMD_DIAG_REQUEST PID\r\n");
        }
        else {
            bsp_pc_write("ERR RMD_DIAG_IO\r\n");
        }
        break;
    case ARM_COMMAND_MOTOR_DIAG_SHOULDER_ACCEL:
        if (rmds_motor_request_diagnostic(&shoulder_motor,
                                          RMDS_COMMAND_READ_ACCELERATION)) {
            bsp_pc_write("OK RMD_DIAG_REQUEST ACCEL\r\n");
        }
        else {
            bsp_pc_write("ERR RMD_DIAG_IO\r\n");
        }
        break;
    case ARM_COMMAND_MOTOR_DIAG_SHOULDER_STATUS:
        if (rmds_motor_request_diagnostic(&shoulder_motor,
                                          RMDS_COMMAND_READ_STATUS_2)) {
            bsp_pc_write("OK RMD_DIAG_REQUEST STATUS\r\n");
        }
        else {
            bsp_pc_write("ERR RMD_DIAG_IO\r\n");
        }
        break;
    case ARM_COMMAND_MOTOR_TUNE_SHOULDER_RAM:
        if (rmds_motor_set_pid(&shoulder_motor, RMDS_COMMAND_WRITE_PID_RAM,
                               command->motor_pid_values)) {
            bsp_pc_write("OK RMD_PID_RAM_SENT\r\n");
        }
        else {
            bsp_pc_write("ERR RMD_PID_IO\r\n");
        }
        break;
    case ARM_COMMAND_MOTOR_TUNE_SHOULDER_ROM:
        if (rmds_motor_set_pid(&shoulder_motor, RMDS_COMMAND_WRITE_PID_ROM,
                               command->motor_pid_values)) {
            bsp_pc_write("OK RMD_PID_ROM_SENT\r\n");
        }
        else {
            bsp_pc_write("ERR RMD_PID_IO\r\n");
        }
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
    case ARM_COMMAND_WRIST_ANGLE:
    {
        const int32_t angle_tenths =
            (int32_t)lroundf(command->wrist_angle_deg * 10.0f);
        char wrist_angle[20];

        if (!bsp_wrist_servo_set_angle_tenths(angle_tenths)) {
            bsp_pc_write("ERR WRIST_ANGLE_RANGE\r\n");
        }
        else {
            format_tenths(angle_tenths, wrist_angle, sizeof(wrist_angle));
            (void)snprintf(response, sizeof(response),
                           "OK WRIST_ANGLE ANGLE=%s\r\n", wrist_angle);
            bsp_pc_write(response);
        }
        break;
    }
    case ARM_COMMAND_WRIST_CENTER:
        (void)bsp_wrist_servo_set_angle_tenths(
            WRIST_SERVO_CENTER_ANGLE_TENTHS);
        bsp_pc_write("OK WRIST_CENTER ANGLE=135.0\r\n");
        break;
    case ARM_COMMAND_WRIST_STATUS:
        write_wrist_status();
        break;
    case ARM_COMMAND_HELP:
        bsp_pc_write("ENABLE | DISABLE | GOTO X Y | STATUS | STOP | "
                     "ZERO TEMPORARY | ZERO SAVE | ZERO PREPARE | ZERO CONFIRM | "
                     "LIFT REFERENCE TOP | LIFT GO TOP|BOTTOM | "
                     "LIFT UP|DOWN|HOME|STOP|STATUS | "
                     "LIFT HEIGHT MM | MAGNET ON|OFF|STATUS | "
                     "WRIST ANGLE DEG | WRIST CENTER | WRIST STATUS | "
                     "PAPER CALIBRATION START|STATUS|SAVE|CLEAR | "
                     "PAPER CAPTURE LB|RB|RT|LT | PAPER GOTO X Y | HELP\r\n");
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

static void handle_f32c_motor_frames(f32c_motor_context_t *motor,
                                     arm_joint_t joint, uint32_t now_ms)
{
    uint8_t frame[MOTOR_FRAME_MAX];
    size_t length;
    size_t offset;
    f32c_feedback_t feedback;
    f32c_parameters_t parameters;

    while (bsp_motor_take_frame(motor->bus, frame, sizeof(frame), &length)) {
        if (f32c_parse_parameters(frame, length, &parameters) &&
            parameters.motor_id == motor->motor_id && pid_operation_active(motor)) {
            handle_pid_parameters(motor, &parameters);
        }
        else {
            offset = 0u;
            while (offset < length) {
                if (f32c_parse_feedback_at(frame, length, offset, &feedback)) {
                    if (feedback.motor_id == motor->motor_id) {
                        const float motor_angle_deg = (float)feedback.value / 10.0f;

                        if (feedback.type == F32C_FEEDBACK_TOTAL_ANGLE) {
                            motor->total_angle_deg = motor_angle_deg;
                            motor->total_angle_valid = true;
                        }
                        else if (feedback.type == F32C_FEEDBACK_MECHANICAL_ANGLE) {
                            motor->mechanical_angle_deg = normalize_degrees(motor_angle_deg);
                            motor->mechanical_angle_ms = now_ms;
                            motor->mechanical_angle_valid = true;
                            if (calibration_state != ARM_CALIBRATION_NONE) {
                                const float joint_angle_deg = joint_angle_from_motor(
                                    joint, motor->mechanical_angle_deg,
                                    motor->zero_offset_deg, motor->direction);
                                arm_controller_on_angle(&controller, joint, joint_angle_deg, now_ms);
                            }
                        }
                    }
                    offset += 9u;
                }
                else {
                    ++offset;
                }
            }
        }
    }
}

static void handle_rmds_motor_frames(rmds_motor_context_t *motor,
                                     arm_joint_t joint, uint32_t now_ms)
{
    uint8_t frame[MOTOR_FRAME_MAX];
    size_t length;
    int64_t total_angle_centideg;
    uint16_t mechanical_angle_centideg;
    int8_t temperature_c;
    uint16_t bus_voltage_decivolts;
    uint8_t error_state;
    uint8_t angle_kp;
    uint8_t angle_ki;
    uint8_t speed_kp;
    uint8_t speed_ki;
    uint8_t iq_kp;
    uint8_t iq_ki;
    int32_t acceleration_dps2;
    int8_t motion_temperature_c;
    int16_t output_power;
    int16_t speed_dps;
    uint16_t encoder;
    char response[RESPONSE_MAX];

    while (bsp_motor_take_frame(motor->bus, frame, sizeof(frame), &length)) {
        if (rmds_parse_multi_turn_angle(frame, length, motor->motor_id,
                                        &total_angle_centideg)) {
            motor->total_angle_deg = (float)total_angle_centideg / 100.0f;
            motor->mechanical_angle_deg = normalize_degrees(motor->total_angle_deg);
            motor->mechanical_angle_ms = now_ms;
            motor->total_angle_valid = true;
            motor->mechanical_angle_valid = true;
            if (calibration_state != ARM_CALIBRATION_NONE) {
                const float joint_angle_deg = joint_angle_from_motor(
                    joint, motor->mechanical_angle_deg,
                    motor->zero_offset_deg, motor->direction);
                arm_controller_on_angle(&controller, joint, joint_angle_deg, now_ms);
            }
        }
        else if (rmds_parse_single_turn_angle(frame, length, motor->motor_id,
                                               &mechanical_angle_centideg)) {
            motor->mechanical_angle_deg =
                normalize_degrees((float)mechanical_angle_centideg / 100.0f);
            motor->mechanical_angle_ms = now_ms;
            motor->mechanical_angle_valid = true;
            if (calibration_state != ARM_CALIBRATION_NONE) {
                const float joint_angle_deg = joint_angle_from_motor(
                    joint, motor->mechanical_angle_deg,
                    motor->zero_offset_deg, motor->direction);
                arm_controller_on_angle(&controller, joint, joint_angle_deg, now_ms);
            }
        }
        else if (rmds_parse_status_1(frame, length, motor->motor_id,
                                     &temperature_c,
                                     &bus_voltage_decivolts, &error_state)) {
            motor->temperature_c = temperature_c;
            motor->bus_voltage_decivolts = bus_voltage_decivolts;
            motor->error_state = error_state;
        }
        else if (rmds_parse_pid(frame, length, motor->motor_id,
                                &angle_kp, &angle_ki, &speed_kp, &speed_ki,
                                &iq_kp, &iq_ki)) {
            (void)snprintf(response, sizeof(response),
                           "RMD PID ANGLE_KP=%u ANGLE_KI=%u SPEED_KP=%u "
                           "SPEED_KI=%u IQ_KP=%u IQ_KI=%u\r\n",
                           (unsigned int)angle_kp, (unsigned int)angle_ki,
                           (unsigned int)speed_kp, (unsigned int)speed_ki,
                           (unsigned int)iq_kp, (unsigned int)iq_ki);
            bsp_pc_write(response);
        }
        else if (rmds_parse_acceleration(frame, length, motor->motor_id,
                                         &acceleration_dps2)) {
            (void)snprintf(response, sizeof(response),
                           "RMD ACCEL DPS2=%ld\r\n",
                           (long)acceleration_dps2);
            bsp_pc_write(response);
        }
        else if (rmds_parse_motion_status(
                     frame, length, motor->motor_id,
                     RMDS_COMMAND_READ_STATUS_2, &motion_temperature_c,
                     &output_power, &speed_dps, &encoder) ||
                 rmds_parse_motion_status(
                     frame, length, motor->motor_id,
                     RMDS_COMMAND_SINGLE_TURN_POSITION, &motion_temperature_c,
                     &output_power, &speed_dps, &encoder)) {
            const char *source = frame[1] == (uint8_t)RMDS_COMMAND_READ_STATUS_2
                ? "9C" : "A6";

            (void)snprintf(response, sizeof(response),
                           "RMD MOTION SOURCE=%s TEMP=%d POWER=%d "
                           "SPEED_DPS=%d ENCODER=%u\r\n",
                           source, (int)motion_temperature_c,
                           (int)output_power, (int)speed_dps,
                           (unsigned int)encoder);
            bsp_pc_write(response);
        }
    }
}

static void handle_ms4005_motor_frames(ms4005_motor_context_t *motor,
                                       arm_joint_t joint, uint32_t now_ms)
{
    bsp_can_frame_t frame;
    int64_t total_angle_centideg;
    int8_t temperature_c;
    int16_t bus_voltage_centivolts;
    int16_t bus_current_centiamps;
    uint8_t motor_state;
    uint8_t error_state;

    while (bsp_can_take_frame(&frame)) {
        if (frame.standard_id != ms4005_can_standard_id(motor->motor_id)) {
            continue;
        }
        if (ms4005_can_parse_multi_turn_angle(
                frame.data, sizeof(frame.data), &total_angle_centideg)) {
            motor->total_angle_deg = (float)total_angle_centideg / 100.0f;
            motor->mechanical_angle_deg = normalize_degrees(motor->total_angle_deg);
            motor->mechanical_angle_ms = now_ms;
            motor->total_angle_valid = true;
            motor->mechanical_angle_valid = true;
            if (calibration_state != ARM_CALIBRATION_NONE) {
                const float joint_angle_deg = motor->direction * shortest_angle_delta(
                    motor->mechanical_angle_deg, motor->zero_offset_deg);
                arm_controller_on_angle(&controller, joint, joint_angle_deg, now_ms);
            }
        }
        else if (ms4005_can_parse_status_1(
                     frame.data, sizeof(frame.data), &temperature_c,
                     &bus_voltage_centivolts, &bus_current_centiamps,
                     &motor_state, &error_state)) {
            motor->temperature_c = temperature_c;
            motor->bus_voltage_centivolts = bus_voltage_centivolts;
            motor->bus_current_centiamps = bus_current_centiamps;
            motor->motor_state = motor_state;
            motor->error_state = error_state;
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
#ifdef ARM_DUAL_MOTOR_SMOKE_TEST
    return dual_motor_smoke_test_main();
#else
    uint32_t now_ms;
    arm_state_t before;
    bool lift_was_active;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    bsp_time_init();
    bsp_serial_init();
    bsp_vision_uart_init();
    bsp_can_init();
    bsp_lift_stepper_init();
    bsp_magnet_init();
    bsp_wrist_servo_init();
    load_saved_calibration();
    arm_controller_init(&controller, make_rmds_motor_port(&shoulder_motor),
                        make_ms4005_motor_port(&elbow_motor), bsp_time_now_ms());
    lift_controller_init(&lift_controller, bsp_time_now_ms(),
                         LIFT_STEPPER_LIMITS_ENABLED != 0u);
    paper_runtime_init(&controller, &lift_controller,
                       calibration_state != ARM_CALIBRATION_NONE,
                       (int16_t)lroundf(shoulder_motor.zero_offset_deg * 10.0f),
                       (int16_t)lroundf(elbow_motor.zero_offset_deg * 10.0f));
    bsp_pc_write("ARM READY DISABLED\r\n");

    for (;;) {
        now_ms = bsp_time_now_ms();
        handle_pc_lines(now_ms);
        paper_runtime_handle_vision(now_ms);
        handle_rmds_motor_frames(&shoulder_motor, ARM_JOINT_SHOULDER, now_ms);
        handle_ms4005_motor_frames(&elbow_motor, ARM_JOINT_ELBOW, now_ms);
        before = arm_controller_state(&controller);
        arm_controller_tick(&controller, now_ms);
        lift_was_active = lift_controller.output_enabled;
        lift_controller_tick(&lift_controller, now_ms,
                             bsp_lift_stepper_lower_limit_active(),
                             bsp_lift_stepper_upper_limit_active());
        bsp_lift_stepper_set_motion(lift_controller.output_enabled,
                                    lift_controller.motion == LIFT_MOTION_UP,
                                    lift_controller.pulse_rate_hz);
        paper_runtime_tick(now_ms);
        if (lift_was_active && !lift_controller.output_enabled) {
            write_lift_status();
        }
        report_state_transition(before, arm_controller_state(&controller));
    }
#endif
}
