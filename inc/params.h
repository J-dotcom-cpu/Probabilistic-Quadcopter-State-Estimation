/*
 * params.h - gains you can change from QGroundControl (Configure -> Parameters)
 *
 * Changes are accepted only while DISARMED and only inside each parameter's
 * range (a typo is refused, QGC then shows the old value). Accepted values are
 * saved in the Tiva's EEPROM straight away, so they survive battery swaps.
 *
 * Rate-loop gains are in "x1000" units so QGC shows them as readable numbers:
 *   ROLL_KP = 2.0  means 0.002 throttle per deg/s of rate error.
 *
 * Trims fix an IMU that is not mounted perfectly level: put the drone on a
 * level surface, read roll and pitch (deg) with the trims at 0, and enter
 * those numbers as ROLL_TRIM and PITCH_TRIM. Roll and pitch then read 0 there.
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

typedef struct {
    float ang_kp;                        /* outer loop, deg/s per deg of angle error   */
    float roll_kp,  roll_ki,  roll_kd;   /* rate loop, x1000 (see above)               */
    float pitch_kp, pitch_ki, pitch_kd;
    float yaw_kp,   yaw_ki;
    float i_max;                         /* cap on each I term, fraction of throttle   */
    float roll_trim, pitch_trim;         /* deg, subtracted from the angle estimate    */
    float reset;                         /* set to 1 in QGC: back to the code defaults */
} params_t;

extern params_t P;                       /* read anywhere; change only via params_set() */

void        params_init(void);           /* defaults, then whatever EEPROM holds        */
int         params_from_eeprom(void);    /* 1 if params_init() loaded saved values      */
int         params_count(void);
const char *params_name(int index);
float       params_get(int index);
int         params_find(const char *id); /* MAVLink param_id (16 chars, maybe no NUL)   */
int         params_set(int index, float value);   /* 0 = accepted and saved,
                                                     -1 = out of range (unchanged)      */
#endif /* PARAMS_H */