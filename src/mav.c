#include "mav.h"
#include "types.h"
#include "cmsis_compiler.h"     /* __disable_irq, __get_PRIMASK, __set_PRIMASK */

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
                mavlink_message_t response_msg;
                mavlink_msg_param_value_pack(system_id, component_id, &response_msg, "param", 0.0, MAV_PARAM_TYPE_REAL32, 1, 0);
                mavlink_queue_append(&response_msg);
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
    mavlink_msg_named_value_int_pack(system_id, component_id, &msg, time_since_boot, name, value);
    mavlink_queue_append(&msg);
}