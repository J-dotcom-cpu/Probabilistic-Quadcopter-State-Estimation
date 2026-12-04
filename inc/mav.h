#ifndef __MAV_H__
#define __MAV_H__
#include "stdint.h"
#include "tm4c123gh6pm.h"
#include "uart.h"
#include "mavlink.h"
#include "types.h"

/*
 * Messages handled (see mav.c):
 *   in : MANUAL_CONTROL (69) sticks, normalised x/y/r -1000..1000, z 0..1000
 *        COMMAND_LONG (76)   arm / disarm
 *        PARAM_REQUEST_LIST (21), MISSION_REQUEST_LIST (43)  so QGC is happy
 *   out: HEARTBEAT (0), ATTITUDE (30, radians), NAMED_VALUE_INT (252),
 *        COMMAND_ACK, PARAM_VALUE, MISSION_COUNT
 */

#define QUEUE_SIZE 16   /* each slot is ~290 bytes of RAM */

void mavlink_queue_append(const mavlink_message_t *msg);
void mavlink_pop_queue(void);       /* sends at most one queued message; call once per loop */

void mavlink_send_message(const mavlink_message_t *msg);
void mavlink_parse(void);           /* runs inside UART1_ISR */

void mavlink_heartbeat_append(void);
void mavlink_attitude_send(angle_t *angle, sensor_t *ag);    /* rad and rad/s */
void mavlink_named_int_append(const char *name, int32_t value); /* name: up to 10 chars */

#endif