/*
 * control.c - cascaded attitude controller
 *   outer loop: angle P   (roll, pitch)      -> rate setpoint
 *   inner loop: rate PID  (roll, pitch, yaw) -> correction
 *   mixer:      X quad, M1 FL, M2 FR, M3 BL, M4 BR
 * Gains come from the parameter table P (params.h), read on every call.
 */
#include <math.h>
#include "control.h"
#include "params.h"

#define GAIN_SCALE  0.001f     /* rate gains are stored x1000 (params.h) */

typedef struct {
    float integral;     /* running sum of e*dt                        */
    float prev_meas;    /* last measured rate, for D                  */
    float d_filt;       /* low-passed derivative of the measurement   */
    int   primed;       /* 0 until prev_meas holds a real value       */
} pid_state_t;

static pid_state_t roll_s, pitch_s, yaw_s;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* INNER LOOP: setpoint and meas in deg/s; kp, ki, kd already scaled.
   hold_i = 1 freezes the integral (it keeps its value but does not grow). */
static float pid_rate(pid_state_t *s, float kp, float ki, float kd, float i_max,
                      float setpoint, float meas, float dt, float throttle, int hold_i)
{
    float e = setpoint - meas;

    /* I: accumulate e*dt, held at 0 on the ground or when I is off, then capped */
    if (!hold_i) s->integral += e * dt;
    if (throttle < THR_I_RESET || ki <= 0.0f) s->integral = 0.0f;
    float I = clampf(ki * s->integral, -i_max, i_max);
    if (ki > 0.0f) s->integral = I / ki;

    /* D: on the measurement, not the error, so a stick move gives no kick;
       low-passed because a 1 kHz derivative of the gyro is mostly noise   */
    if (!s->primed) { s->prev_meas = meas; s->primed = 1; }
    float d_raw = -(meas - s->prev_meas) / dt;
    s->prev_meas = meas;
    float rc = 1.0f / (2.0f * 3.14159265f * D_LPF_HZ);
    s->d_filt += (dt / (rc + dt)) * (d_raw - s->d_filt);

    return kp * e + I + kd * s->d_filt;
}

/* OUTER LOOP: angle error (deg) -> rate setpoint (deg/s) */
static float angle_p(float kp, float angle_sp, float angle)
{
    return clampf(kp * (angle_sp - angle), -RATE_SP_MAX, RATE_SP_MAX);
}

void control_update(float dt, float thr,
                    float roll_sp, float pitch_sp, float yaw_rate_sp,
                    float roll, float pitch,
                    float gx, float gy, float gz,
                    float m[4])
{
    /* outer loop (roll, pitch) */
    float roll_rate_sp  = angle_p(P.ang_kp, roll_sp,  roll);
    float pitch_rate_sp = angle_p(P.ang_kp, pitch_sp, pitch);

    /* I builds up only near the target angle: resting on a stop at 36 deg
       used to fill it before lift-off and throw the drone past level      */
    int hold_roll  = fabsf(roll_sp  - roll)  > I_WINDOW_DEG;
    int hold_pitch = fabsf(pitch_sp - pitch) > I_WINDOW_DEG;

    /* inner loop (all three) */
    float r = pid_rate(&roll_s,  P.roll_kp  * GAIN_SCALE, P.roll_ki  * GAIN_SCALE,
                       P.roll_kd  * GAIN_SCALE, P.i_max, roll_rate_sp,  gx, dt, thr, hold_roll);
    float p = pid_rate(&pitch_s, P.pitch_kp * GAIN_SCALE, P.pitch_ki * GAIN_SCALE,
                       P.pitch_kd * GAIN_SCALE, P.i_max, pitch_rate_sp, gy, dt, thr, hold_pitch);
    float y = pid_rate(&yaw_s,   P.yaw_kp   * GAIN_SCALE, P.yaw_ki   * GAIN_SCALE,
                       0.0f,                    P.i_max, yaw_rate_sp,   gz, dt, thr, 0);

    /* above TPA_THR every % of motor command pushes harder (thrust grows with
       throttle squared), so scale the corrections down: the drone then reacts
       the same at hover throttle as on the rig at 20 %                        */
    if (thr > TPA_THR) {
        float tpa = TPA_THR / thr;
        r *= tpa;
        p *= tpa;
        y *= tpa;
    }

    /* corrections can never be bigger than the throttle itself: at zero throttle
       the motors stay at idle even when the drone is tilted (on the rig, ROLL_KP 3.4
       spun one side up to 50 % with the throttle at zero and flipped the drone) */
    r = clampf(r, -thr, thr);
    p = clampf(p, -thr, thr);
    y = clampf(y, -thr, thr);

    /* mixer - signs checked with the props off (test table, all rows passed) */
    m[0] = thr + r + p - y;   /* M1 front-left  */
    m[1] = thr - r + p + y;   /* M2 front-right */
    m[2] = thr + r - p + y;   /* M3 back-left   */
    m[3] = thr - r - p - y;   /* M4 back-right  */
    for (int i = 0; i < 4; i++) m[i] = clampf(m[i], MOTOR_IDLE, 1.0f);
}

void control_reset(void)
{
    pid_state_t zero = {0.0f, 0.0f, 0.0f, 0};
    roll_s = pitch_s = yaw_s = zero;
}