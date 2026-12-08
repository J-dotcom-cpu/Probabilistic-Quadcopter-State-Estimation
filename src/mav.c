#include "mav.h"
#include "types.h"
#include "cmsis_compiler.h"     /* __disable_irq, __get_PRIMASK, __set_PRIMASK */
#include <string.h>
#include "params.h"

/* defined in main.c */
extern volatile uint32_t time_since_boot;   /* ms                                   */
extern volatile uint32_t last_rc_ms;        /* time of the last MANUAL_CONTROL      */
extern volatile int controllerX, controllerY, controllerZ, controllerR;
extern volatile int ArmMotors;
extern volatile int ArmAllowed;             /* 0 while the IMU failed or in bench mode */

#define ARM_THROTTLE_MAX 50     /* refuse to arm unless throttle (z, 0..1000) is below this */
#define RC_FRESH_MS      500    /* refuse to arm unless sticks arrived this recently        */

static const uint32_t system_id = 1;
static const uint8_t component_id = 1;

static volatile int msg_queue_tail = 0;
static volatile int msg_queue_head = 0;

static mavlink_message_t msg_queue[QUEUE_SIZE];

/* parameter requests: the UART interrupt only notes them here,
   mavlink_params_service() in the main loop answers them          */
static volatile int   param_list_next   = -1;   /* next index to stream, -1 = idle */
static volatile int   param_read_req    = -1;   /* one parameter asked for         */
static volatile int   param_set_pending = 0;
static volatile int   param_set_index;
static volatile float param_set_value;


void mavlink_queue_append(const mavlink_message_t* msg) {
    uint32_t primask = __get_PRIMASK();    /* remember whether interrupts were on */
    __disable_irq();
    if((msg_queue_tail + 1)%QUEUE_SIZE == msg_queue_head) {
        __set_PRIMASK(primask); return;    /* queue full: drop this message */
    }
    msg_queue[msg_queue_tail] = *msg;
    msg_queue_tail = (msg_queue_tail + 1)%QUEUE_SIZE;
    __set_PRIMASK(primask);                /* put them back the way they were */
}

void mavlink_pop_queue(void) {
    if(msg_queue_head == msg_queue_tail) return;
    mavlink_send_message(&msg_queue[msg_queue_head]);
    msg_queue_head = (msg_queue_head + 1)%QUEUE_SIZE;
}

void mavlink_send_message(const mavlink_message_t* msg) {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buffer, msg);
    for(int i=0; i<len; i++) {
        UART1_PutByte(buffer[i]);
    }
}

void mavlink_parse(void) {
    for(;;){
        uint8_t byte;
        if(UART1_ReadByte(&byte) < 0) {
            break;
        }

        static mavlink_message_t msg;
        static mavlink_status_t status;

        if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status)) {
            switch (msg.msgid) {
            case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
                mavlink_param_request_list_t req;
                mavlink_msg_param_request_list_decode(&msg, &req);
                if(req.target_system != system_id || (req.target_component != component_id && req.target_component != 0)) break;
                param_list_next = 0;              /* the main loop sends them, one per loop */
                break;
            }

            case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
                mavlink_param_request_read_t req;
                mavlink_msg_param_request_read_decode(&msg, &req);
                if(req.target_system != system_id || (req.target_component != component_id && req.target_component != 0)) break;
                int i = (req.param_index >= 0) ? req.param_index : params_find(req.param_id);
                if(i >= 0 && i < params_count()) param_read_req = i;
                break;
            }

            case MAVLINK_MSG_ID_PARAM_SET: {
                mavlink_param_set_t set;
                mavlink_msg_param_set_decode(&msg, &set);
                if(set.target_system != system_id || (set.target_component != component_id && set.target_component != 0)) break;
                int i = params_find(set.param_id);
                if(i < 0) break;                  /* unknown name: QGC will time out */
                param_set_index   = i;
                param_set_value   = set.param_value;
                param_set_pending = 1;            /* applied in the main loop (EEPROM) */
                break;
            }

            case MAVLINK_MSG_ID_COMMAND_LONG: {
                mavlink_command_long_t cmd;
                mavlink_message_t command_ack;
                int8_t result = MAV_RESULT_UNSUPPORTED;

                mavlink_msg_command_long_decode(&msg, &cmd);
                if(cmd.target_system != system_id || (cmd.target_component != component_id && cmd.target_component != 0)) break;

                if(cmd.command == MAV_CMD_COMPONENT_ARM_DISARM) {
                    int arm = (cmd.param1 > 0.5f);
                    if(arm && (!ArmAllowed
                               || controllerZ > ARM_THROTTLE_MAX                      /* stick not at the bottom */
                               || time_since_boot - last_rc_ms > RC_FRESH_MS)) {      /* no sticks: joystick off? */
                        result = MAV_RESULT_DENIED;
                    } else {
                        ArmMotors = arm;                  /* disarm is always allowed */
                        result = MAV_RESULT_ACCEPTED;
                    }
                }

                mavlink_msg_command_ack_pack(system_id, component_id, &command_ack, cmd.command, result, 0, 0, msg.sysid, msg.compid);
                mavlink_queue_append(&command_ack);
                break;
            }

            case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
                mavlink_mission_request_list_t req;
                mavlink_msg_mission_request_list_decode(&msg, &req);
                if(req.target_system != system_id || (req.target_component != component_id && req.target_component != 0)) break;

                mavlink_message_t mission_count;
                mavlink_msg_mission_count_pack(system_id, component_id, &mission_count, msg.sysid, msg.compid, 0, req.mission_type, 0);
                mavlink_queue_append(&mission_count);
                break;
            }

            case MAVLINK_MSG_ID_MANUAL_CONTROL: {
                mavlink_manual_control_t control;
                mavlink_msg_manual_control_decode(&msg, &control);
                if(control.target != system_id) break;
                controllerX = control.x; controllerY = control.y; controllerZ = control.z;
                controllerR = control.r;
                last_rc_ms = time_since_boot;     /* failsafe: main loop disarms if this gets old */
                break;
            }

            default:
                break;
            }
        }
    }
    UART1_RX_Clear();
}

void UART1_ISR(void) {
    mavlink_parse();
}


void mavlink_heartbeat_append(void) {
    mavlink_message_t msg;
    uint8_t mav_mode = ArmMotors? MAV_MODE_AUTO_ARMED : MAV_MODE_AUTO_DISARMED;

    mavlink_msg_heartbeat_pack(system_id, component_id, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, mav_mode, 0, MAV_STATE_ACTIVE);
    mavlink_queue_append(&msg);
}

void mavlink_attitude_send(angle_t* angle, sensor_t* ag) {
    mavlink_message_t msg;
    mavlink_msg_attitude_pack(system_id, component_id, &msg, time_since_boot, angle->X, angle->Y, angle->Z, ag->gx, ag->gy, ag->gz);
    mavlink_queue_append(&msg);
}

void mavlink_named_int_append(const char *name, int32_t value) {
    mavlink_message_t msg;
    char id[10] = {0};                    /* MAVLink copies exactly 10 bytes */
    size_t n = strlen(name);
    memcpy(id, name, n < sizeof id ? n : sizeof id);
    mavlink_msg_named_value_int_pack(system_id, component_id, &msg, time_since_boot, id, value);
    mavlink_queue_append(&msg);
}

void mavlink_motors_append(const float m[4], int armed) {
    /* SERVO_OUTPUT_RAW (36): the pulse each ESC is given, in us (1000 = stopped, 2000 = full),
       same mapping as pwm.c. servo1..4 = M1 front-left, M2 front-right, M3 back-left,
       M4 back-right. Disarmed: all 1000.                                                    */
    mavlink_message_t msg;
    uint16_t us[4];
    for (int i = 0; i < 4; i++) {
        float v = armed ? m[i] : 0.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        us[i] = (uint16_t)(1000.0f + 1000.0f * v + 0.5f);
    }
    mavlink_msg_servo_output_raw_pack(system_id, component_id, &msg, time_since_boot * 1000u, 0,
                                      us[0], us[1], us[2], us[3], 0, 0, 0, 0,
                                      0, 0, 0, 0, 0, 0, 0, 0);
    mavlink_queue_append(&msg);
}


/* ---- parameters ------------------------------------------------------------ */

static void param_send(int i) {
    mavlink_message_t msg;
    char id[16] = {0};                    /* MAVLink copies exactly 16 bytes */
    const char *name = params_name(i);
    size_t n = strlen(name);
    memcpy(id, name, n < sizeof id ? n : sizeof id);
    mavlink_msg_param_value_pack(system_id, component_id, &msg, id, params_get(i),
                                 MAV_PARAM_TYPE_REAL32, (uint16_t)params_count(), (uint16_t)i);
    mavlink_queue_append(&msg);
}

/* Call once per main-loop pass: answers at most one parameter request. */
void mavlink_params_service(void) {
    if(param_set_pending) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        int   i = param_set_index;
        float v = param_set_value;
        param_set_pending = 0;
        __set_PRIMASK(primask);

        if(!ArmMotors) {                  /* changes only while disarmed */
            int is_reset = (strcmp(params_name(i), "PARAM_RESET") == 0);
            if(params_set(i, v) == 0 && is_reset && v >= 0.5f)
                param_list_next = 0;      /* every value changed: send them all again */
        }
        param_send(i);                    /* reply with the value now in use: the new one
                                             if accepted, the old one if refused */
        return;
    }
    if(param_read_req >= 0) {
        int i = param_read_req;
        param_read_req = -1;
        param_send(i);
        return;
    }
    if(param_list_next >= 0) {
        param_send(param_list_next);
        if(++param_list_next >= params_count()) param_list_next = -1;
    }
}