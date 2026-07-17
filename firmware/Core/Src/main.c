#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "arm_config.h"
#include "arm_controller.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "command_parser.h"
#include "f32c_protocol.h"
#include "misc.h"
#include "stm32f10x.h"

#define MOTOR_FRAME_MAX 16u
#define PC_LINE_MAX 96u
#define RESPONSE_MAX 192u

typedef struct {
    bsp_motor_t bus;
    uint8_t motor_id;
    float direction;
    float zero_offset_deg;
} f32c_motor_context_t;

static arm_controller_t controller;
static bool awaiting_zero_result;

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

static void handle_command(const arm_command_t *command, uint32_t now_ms)
{
    arm_result_t result;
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
        awaiting_zero_result = false;
        report_result(arm_controller_disable(&controller), "OK DISABLED\r\n");
        break;
    case ARM_COMMAND_STOP:
        awaiting_zero_result = false;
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
            awaiting_zero_result = true;
            bsp_pc_write("OK ZEROING\r\n");
        }
        else {
            bsp_pc_write(result_error(result));
        }
        break;
    case ARM_COMMAND_HELP:
        bsp_pc_write("ENABLE | DISABLE | GOTO X Y | STATUS | STOP | "
                     "ZERO PREPARE | ZERO CONFIRM | HELP\r\n");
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

    while (bsp_motor_take_frame(motor->bus, frame, sizeof(frame), &length)) {
        if (f32c_parse_feedback(frame, length, &feedback) &&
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
        bsp_pc_write("OK REACHED\r\n");
    }
    else if (after == ARM_STATE_READY && before == ARM_STATE_ENABLING) {
        bsp_pc_write(awaiting_zero_result ? "OK ZEROED\r\n" : "OK ENABLED\r\n");
        awaiting_zero_result = false;
    }
    else if (after == ARM_STATE_FAULT) {
        bsp_pc_write(result_error(arm_controller_fault(&controller)));
        awaiting_zero_result = false;
    }
}

int main(void)
{
    uint32_t now_ms;
    arm_state_t before;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    bsp_time_init();
    bsp_serial_init();
    arm_controller_init(&controller, make_motor_port(&shoulder_motor),
                        make_motor_port(&elbow_motor), bsp_time_now_ms());
    bsp_pc_write("ARM READY DISABLED\r\n");

    for (;;) {
        now_ms = bsp_time_now_ms();
        handle_pc_lines(now_ms);
        handle_motor_frames(&shoulder_motor, ARM_JOINT_SHOULDER, now_ms);
        handle_motor_frames(&elbow_motor, ARM_JOINT_ELBOW, now_ms);
        before = arm_controller_state(&controller);
        arm_controller_tick(&controller, now_ms);
        report_state_transition(before, arm_controller_state(&controller));
    }
}
