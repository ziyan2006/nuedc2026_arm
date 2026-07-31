#include "dual_motor_smoke_test.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bsp_can.h"
#include "bsp_serial.h"
#include "bsp_time.h"
#include "ms4005_can_protocol.h"
#include "rmds_protocol.h"
#include "stm32f10x.h"

#define SMOKE_RMDS_DEFAULT_ID 1u
#define SMOKE_MS4005_ID 1u
#define SMOKE_MOVE_ANGLE_CENTIDEG 1000
#define SMOKE_RMDS_SPEED_DPS 5
#define SMOKE_MOVE_SPEED_DPS 30u
#define SMOKE_FEEDBACK_PERIOD_MS 250u
#define SMOKE_MOVE_PERIOD_MS 3000u
#define SMOKE_POSITION_COMMAND_PERIOD_MS 100u
#define SMOKE_FEEDBACK_TIMEOUT_MS 1000u
#define SMOKE_INITIAL_DISCOVERY_TIMEOUT_MS 12000u
#define SMOKE_RMDS_SCAN_INTERVAL_MS 75u
#define SMOKE_RMDS_MIN_ID 1u
#define SMOKE_RMDS_MAX_ID 32u

static const uint32_t smoke_rmds_baudrates[] = {
    9600u, 19200u, 57600u, 115200u
};
#define SMOKE_RMDS_BAUDRATE_COUNT \
    (sizeof(smoke_rmds_baudrates) / sizeof(smoke_rmds_baudrates[0]))

typedef enum {
    SMOKE_WAITING_FOR_FEEDBACK = 0,
    SMOKE_RUNNING,
    SMOKE_FAULT
} smoke_state_t;

static int64_t shoulder_angle_centideg;
static int64_t elbow_angle_centideg;
static int64_t shoulder_origin_centideg;
static int64_t elbow_origin_centideg;
static int32_t elbow_target_centideg;
static int8_t elbow_temperature_c;
static int16_t elbow_bus_voltage_centivolts;
static int16_t elbow_bus_current_centiamps;
static int16_t elbow_command_power;
static int16_t elbow_command_speed_dps;
static uint16_t elbow_command_encoder;
static uint8_t elbow_motor_state;
static uint8_t elbow_error_state;
static bool shoulder_angle_valid;
static bool elbow_angle_valid;
static bool elbow_status_valid;
static bool elbow_position_reply_valid;
static bool shoulder_available;
static bool elbow_available;
static bool shoulder_detected;
static bool rmds_scan_complete;
static bool rmds_scan_baud_configured;
static int8_t move_sign = 1;
static uint8_t shoulder_motor_id;
static uint8_t next_rmds_scan_id;
static uint8_t rmds_scan_baud_index;
static smoke_state_t state;
static uint32_t next_feedback_ms;
static uint32_t feedback_deadline_ms;
static uint32_t next_move_ms;
static uint32_t next_position_command_ms;
static uint32_t next_rmds_scan_ms;

static bool deadline_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void send_rmds_simple_to_id(uint8_t motor_id, rmds_command_t command)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];
    size_t length;

    length = rmds_build_simple(motor_id, command,
                               frame, sizeof(frame));
    if (length == 0u || !bsp_motor_send(BSP_MOTOR_SHOULDER, frame, length)) {
        bsp_pc_write("ERR SMOKE_RS485_TX\r\n");
    }
}

static void send_rmds_simple(rmds_command_t command)
{
    send_rmds_simple_to_id(shoulder_motor_id, command);
}

static void send_rmds_speed(int32_t speed_centidps)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];
    size_t length;

    length = rmds_build_speed(shoulder_motor_id, speed_centidps,
                              frame, sizeof(frame));
    if (length == 0u || !bsp_motor_send(BSP_MOTOR_SHOULDER, frame, length)) {
        bsp_pc_write("ERR SMOKE_RS485_SPEED_TX\r\n");
    }
}

static void scan_rmds_bus(uint32_t now_ms)
{
    if (shoulder_detected || rmds_scan_complete ||
        !deadline_reached(now_ms, next_rmds_scan_ms)) {
        return;
    }

    if (!rmds_scan_baud_configured) {
        if (!bsp_motor_set_baudrate(
                BSP_MOTOR_SHOULDER,
                smoke_rmds_baudrates[rmds_scan_baud_index])) {
            bsp_pc_write("ERR SMOKE_RS485_BAUD_CONFIG\r\n");
            rmds_scan_complete = true;
            return;
        }
        rmds_scan_baud_configured = true;
        next_rmds_scan_ms = now_ms;
        return;
    }

    send_rmds_simple_to_id(next_rmds_scan_id,
                           RMDS_COMMAND_READ_MULTI_TURN_ANGLE);
    if (next_rmds_scan_id == SMOKE_RMDS_MAX_ID) {
        if (rmds_scan_baud_index + 1u < SMOKE_RMDS_BAUDRATE_COUNT) {
            ++rmds_scan_baud_index;
            next_rmds_scan_id = SMOKE_RMDS_MIN_ID;
            rmds_scan_baud_configured = false;
            next_rmds_scan_ms = now_ms + SMOKE_RMDS_SCAN_INTERVAL_MS;
        }
        else {
            rmds_scan_complete = true;
            bsp_pc_write("WARN SMOKE_RS485_NO_REPLY BAUDS=9600,19200,57600,115200 IDS=1-32\r\n");
        }
    }
    else {
        ++next_rmds_scan_id;
        next_rmds_scan_ms = now_ms + SMOKE_RMDS_SCAN_INTERVAL_MS;
    }
}

static void send_ms4005_simple(ms4005_can_command_t command)
{
    uint8_t frame[MS4005_CAN_FRAME_LENGTH];

    if (!ms4005_can_build_simple(command, frame, sizeof(frame)) ||
        !bsp_can_send(ms4005_can_standard_id(SMOKE_MS4005_ID), frame)) {
        bsp_pc_write("ERR SMOKE_CAN_TX\r\n");
    }
}

static void request_feedback(void)
{
    if (shoulder_detected) {
        send_rmds_simple(RMDS_COMMAND_READ_MULTI_TURN_ANGLE);
    }
    send_ms4005_simple(MS4005_CAN_COMMAND_READ_MULTI_TURN_ANGLE);
}

static void request_available_feedback(void)
{
    if (shoulder_available) {
        send_rmds_simple(RMDS_COMMAND_READ_MULTI_TURN_ANGLE);
    }
    if (elbow_available) {
        send_ms4005_simple(MS4005_CAN_COMMAND_READ_MULTI_TURN_ANGLE);
        send_ms4005_simple(MS4005_CAN_COMMAND_READ_STATUS_1);
    }
}

static bool available_feedback_received(void)
{
    return (!shoulder_available || shoulder_angle_valid) &&
           (!elbow_available || elbow_angle_valid);
}

static void set_position_targets(void)
{
    if (elbow_available) {
        elbow_target_centideg = (int32_t)(elbow_origin_centideg +
            (int64_t)move_sign * SMOKE_MOVE_ANGLE_CENTIDEG);
    }
}

static void send_stop_commands(void)
{
    send_rmds_simple(RMDS_COMMAND_MOTOR_STOP);
    send_ms4005_simple(MS4005_CAN_COMMAND_MOTOR_STOP);
    send_ms4005_simple(MS4005_CAN_COMMAND_MOTOR_OFF);
}

static void send_position_commands(void)
{
    uint8_t ms4005_frame[MS4005_CAN_FRAME_LENGTH];
    if (elbow_available) {
        if (!ms4005_can_build_multi_turn_position(
                SMOKE_MOVE_SPEED_DPS, elbow_target_centideg,
                ms4005_frame, sizeof(ms4005_frame)) ||
            !bsp_can_send(ms4005_can_standard_id(SMOKE_MS4005_ID),
                          ms4005_frame)) {
            bsp_pc_write("ERR SMOKE_CAN_POSITION_TX\r\n");
        }
    }
}

static void report_feedback(void)
{
    char response[192];

    if (elbow_status_valid) {
        if (elbow_position_reply_valid) {
            (void)snprintf(response, sizeof(response),
                           "SMOKE FEEDBACK SHOULDER=%.2f ELBOW=%.2f MS_STATE=0x%02X MS_ERR=0x%02X MS_V=%.2f MS_I=%.2f A4_POWER=%d A4_SPEED=%d\r\n",
                           (double)shoulder_angle_centideg / 100.0,
                           (double)elbow_angle_centideg / 100.0,
                           elbow_motor_state, elbow_error_state,
                           (double)elbow_bus_voltage_centivolts / 100.0,
                           (double)elbow_bus_current_centiamps / 100.0,
                           elbow_command_power, elbow_command_speed_dps);
        }
        else {
            (void)snprintf(response, sizeof(response),
                           "SMOKE FEEDBACK SHOULDER=%.2f ELBOW=%.2f MS_STATE=0x%02X MS_ERR=0x%02X MS_V=%.2f MS_I=%.2f A4_REPLY=0\r\n",
                           (double)shoulder_angle_centideg / 100.0,
                           (double)elbow_angle_centideg / 100.0,
                           elbow_motor_state, elbow_error_state,
                           (double)elbow_bus_voltage_centivolts / 100.0,
                           (double)elbow_bus_current_centiamps / 100.0);
        }
    }
    else {
        (void)snprintf(response, sizeof(response),
                       "SMOKE FEEDBACK SHOULDER=%.2f ELBOW=%.2f MS_STATE=NA\r\n",
                       (double)shoulder_angle_centideg / 100.0,
                       (double)elbow_angle_centideg / 100.0);
    }
    bsp_pc_write(response);
}

static void report_feedback_timeout(void)
{
    char response[160];

    (void)snprintf(response, sizeof(response),
                   "ERR SMOKE_FEEDBACK_TIMEOUT SHOULDER_VALID=%u ELBOW_VALID=%u CAN_LEC=%u CAN_TEC=%u CAN_REC=%u\r\n",
                   shoulder_angle_valid ? 1u : 0u, elbow_angle_valid ? 1u : 0u,
                   bsp_can_last_error_code(), bsp_can_transmit_error_count(),
                   bsp_can_receive_error_count());
    bsp_pc_write(response);
}

static void handle_rmds_frames(void)
{
    uint8_t frame[RMDS_MAX_FRAME_LENGTH];
    size_t length;
    int64_t angle;

    while (bsp_motor_take_frame(BSP_MOTOR_SHOULDER, frame,
                                sizeof(frame), &length)) {
        if (length >= 3u && frame[2] >= SMOKE_RMDS_MIN_ID &&
            frame[2] <= SMOKE_RMDS_MAX_ID &&
            rmds_parse_multi_turn_angle(frame, length, frame[2], &angle)) {
            if (!shoulder_detected) {
                shoulder_motor_id = frame[2];
                shoulder_detected = true;
                bsp_pc_write("SMOKE RS485 DETECTED\r\n");
            }
            shoulder_angle_centideg = angle;
            shoulder_angle_valid = true;
        }
    }
}

static void handle_ms4005_frames(void)
{
    bsp_can_frame_t frame;
    int64_t angle;

    while (bsp_can_take_frame(&frame)) {
        if (frame.standard_id == ms4005_can_standard_id(SMOKE_MS4005_ID) &&
            ms4005_can_parse_multi_turn_angle(
                frame.data, sizeof(frame.data), &angle)) {
            elbow_angle_centideg = angle;
            elbow_angle_valid = true;
        }
        else if (frame.standard_id == ms4005_can_standard_id(SMOKE_MS4005_ID) &&
                 ms4005_can_parse_status_1(
                     frame.data, sizeof(frame.data), &elbow_temperature_c,
                     &elbow_bus_voltage_centivolts,
                     &elbow_bus_current_centiamps, &elbow_motor_state,
                     &elbow_error_state)) {
            elbow_status_valid = true;
        }
        else if (frame.standard_id == ms4005_can_standard_id(SMOKE_MS4005_ID) &&
                 ms4005_can_parse_status_2(
                     frame.data, sizeof(frame.data),
                     MS4005_CAN_COMMAND_MULTI_TURN_POSITION,
                     &elbow_temperature_c, &elbow_command_power,
                     &elbow_command_speed_dps, &elbow_command_encoder)) {
            elbow_position_reply_valid = true;
        }
    }
}

static void enter_fault(void)
{
    if (state != SMOKE_FAULT) {
        send_stop_commands();
        report_feedback_timeout();
    }
    state = SMOKE_FAULT;
}

static void start_motion(uint32_t now_ms)
{
    if (shoulder_available) {
        send_rmds_speed(SMOKE_RMDS_SPEED_DPS * 100);
    }
    if (elbow_available) {
        send_ms4005_simple(MS4005_CAN_COMMAND_MOTOR_RUN);
        send_ms4005_simple(MS4005_CAN_COMMAND_READ_STATUS_1);
    }
    state = SMOKE_RUNNING;
    move_sign = 1;
    shoulder_origin_centideg = shoulder_angle_centideg;
    elbow_origin_centideg = elbow_angle_centideg;
    set_position_targets();
    next_move_ms = now_ms + SMOKE_MOVE_PERIOD_MS;
    next_position_command_ms = now_ms;
    next_feedback_ms = now_ms;
    feedback_deadline_ms = now_ms + SMOKE_FEEDBACK_TIMEOUT_MS;
    if (!shoulder_available || !elbow_available) {
        bsp_pc_write("WARN SMOKE_PARTIAL_FEEDBACK\r\n");
    }
    bsp_pc_write("SMOKE RUNNING RMDS_SPEED=5DPS MS4005_SPEED=30DPS\r\n");
}

int dual_motor_smoke_test_main(void)
{
    uint32_t now_ms;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    bsp_time_init();
    bsp_serial_init();
    bsp_can_init();
    bsp_pc_write("DUAL MOTOR SMOKE READY CAN=1Mbps RS485=SCAN ID=1-32 BAUDS=9600,19200,57600,115200\r\n");
    state = SMOKE_WAITING_FOR_FEEDBACK;
    shoulder_available = false;
    elbow_available = false;
    shoulder_detected = false;
    rmds_scan_complete = false;
    rmds_scan_baud_configured = false;
    shoulder_motor_id = SMOKE_RMDS_DEFAULT_ID;
    next_rmds_scan_id = SMOKE_RMDS_MIN_ID;
    rmds_scan_baud_index = 0u;
    next_feedback_ms = bsp_time_now_ms();
    next_rmds_scan_ms = next_feedback_ms;
    feedback_deadline_ms = next_feedback_ms +
        SMOKE_INITIAL_DISCOVERY_TIMEOUT_MS;

    for (;;) {
        now_ms = bsp_time_now_ms();
        handle_rmds_frames();
        handle_ms4005_frames();
        scan_rmds_bus(now_ms);

        if (state == SMOKE_WAITING_FOR_FEEDBACK) {
            if (deadline_reached(now_ms, next_feedback_ms)) {
                request_feedback();
                next_feedback_ms = now_ms + SMOKE_FEEDBACK_PERIOD_MS;
            }
            if (shoulder_angle_valid && elbow_angle_valid) {
                shoulder_available = true;
                elbow_available = true;
                report_feedback();
                start_motion(now_ms);
            }
            else if (deadline_reached(now_ms, feedback_deadline_ms)) {
                shoulder_available = shoulder_angle_valid;
                elbow_available = elbow_angle_valid;
                if (shoulder_available || elbow_available) {
                    report_feedback_timeout();
                    start_motion(now_ms);
                }
                else {
                    enter_fault();
                }
            }
        }
        else if (state == SMOKE_RUNNING) {
            if (deadline_reached(now_ms, next_feedback_ms)) {
                request_available_feedback();
                next_feedback_ms = now_ms + SMOKE_FEEDBACK_PERIOD_MS;
            }
            if (deadline_reached(now_ms, next_move_ms)) {
                move_sign = (int8_t)-move_sign;
                set_position_targets();
                if (shoulder_available) {
                    send_rmds_speed(move_sign * SMOKE_RMDS_SPEED_DPS * 100);
                }
                next_move_ms = now_ms + SMOKE_MOVE_PERIOD_MS;
            }
            if (deadline_reached(now_ms, next_position_command_ms)) {
                send_position_commands();
                next_position_command_ms =
                    now_ms + SMOKE_POSITION_COMMAND_PERIOD_MS;
            }
            if (deadline_reached(now_ms, feedback_deadline_ms)) {
                enter_fault();
            }
            else if (available_feedback_received()) {
                feedback_deadline_ms = now_ms + SMOKE_FEEDBACK_TIMEOUT_MS;
                report_feedback();
                if (shoulder_available) {
                    shoulder_angle_valid = false;
                }
                if (elbow_available) {
                    elbow_angle_valid = false;
                }
            }
        }
    }
}
