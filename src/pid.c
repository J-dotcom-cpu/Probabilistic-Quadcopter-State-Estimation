// control.h
typedef struct {
    float kp, ki, kd;
    float integral, prev_err;
    float i_max;            // cap on the I contribution (e.g. 0.25 = 25 % throttle)
} pid_t;

// control.c
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* INNER LOOP: exactly the diagram. setpoint = desired rate, meas = gyro (deg/s) */
float pid_rate(pid_t *p, float setpoint, float meas, float dt, float throttle)
{
    float e = setpoint - meas;                          // e(t) = Axis_des - Gyro_axis

    p->integral += e * dt;                              // I_prev + e*dt
    if (throttle < 0.06f) p->integral = 0.0f;           // safety 1: no build-up on the ground
    float I = clampf(p->ki * p->integral, -p->i_max, p->i_max);   // safety 2: saturate
    if (p->ki > 0.0f) p->integral = I / p->ki;          // keep the stored sum consistent with the clamp

    float D = p->kd * (e - p->prev_err) / dt;           // (e - e_prev) / dt
    p->prev_err = e;

    return p->kp * e + I + D;                           // Output
}

/* OUTER LOOP: angle P -> rate setpoint (deg/s) */
float angle_p(float kp, float angle_sp, float angle)
{
    return clampf(kp * (angle_sp - angle), -200.0f, 200.0f);
}