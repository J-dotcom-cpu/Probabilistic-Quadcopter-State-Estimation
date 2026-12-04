/*
 * control.c - cascaded attitude controller
 *   outer loop: angle P   (roll, pitch)      -> rate setpoint
 *   inner loop: rate PID  (roll, pitch, yaw) -> correction
 *   mixer:      X quad, M1 FL, M2 FR, M3 BL, M4 BR
 */
#include "control.h"

typedef struct {
    float kp, ki, kd;
    float integral;     /* running sum of e*dt                 */
    float prev_err;     /* error from the last step, for D     */
    float i_max;        /* cap on the I contribution           */
} pid_ctrl_t;           /* not "pid_t": that name is taken by <sys/types.h> */

static pid_ctrl_t roll_r  = {KP_R, KI_R, KD_R, 0.0f, 0.0f, I_MAX};
static pid_ctrl_t pitch_r = {KP_R, KI_R, KD_R, 0.0f, 0.0f, I_MAX};
static pid_ctrl_t yaw_r   = {KP_Y, KI_Y, 0.0f, 0.0f, 0.0f, I_MAX};

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* INNER LOOP: setpoint and meas in deg/s */
static float pid_rate(pid_ctrl_t *p, float setpoint, float meas, float dt, float throttle)
{
    float e = setpoint - meas;

    p->integral += e * dt;
    if (throttle < THR_I_RESET) p->integral = 0.0f;               /* no build-up on the ground */
    float I = clampf(p->ki * p->integral, -p->i_max, p->i_max);   /* saturate                  */
    if (p->ki > 0.0f) p->integral = I / p->ki;                    /* keep the sum in step      */

    float D = p->kd * (e - p->prev_err) / dt;
    p->prev_err = e;

    return p->kp * e + I + D;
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
    float roll_rate_sp  = angle_p(KP_ANGLE, roll_sp,  roll);
    float pitch_rate_sp = angle_p(KP_ANGLE, pitch_sp, pitch);

    /* inner loop (all three) */
    float r = pid_rate(&roll_r,  roll_rate_sp,  gx, dt, thr);
    float p = pid_rate(&pitch_r, pitch_rate_sp, gy, dt, thr);
    float y = pid_rate(&yaw_r,   yaw_rate_sp,   gz, dt, thr);

    /* mixer - CHECK EVERY SIGN with the props off (see the test table) */
    m[0] = thr + r + p - y;   /* M1 front-left  */
    m[1] = thr - r + p + y;   /* M2 front-right */
    m[2] = thr + r - p + y;   /* M3 back-left   */
    m[3] = thr - r - p - y;   /* M4 back-right  */
    for (int i = 0; i < 4; i++) m[i] = clampf(m[i], MOTOR_IDLE, 1.0f);
}

void control_reset(void)
{
    roll_r.integral = pitch_r.integral = yaw_r.integral = 0.0f;
    roll_r.prev_err = pitch_r.prev_err = yaw_r.prev_err = 0.0f;
}
