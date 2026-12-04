/*
 * control.h - cascaded attitude controller (outer angle P, inner rate PID) + X mixer
 *
 * Units: angles in deg, rates in deg/s, throttle and motor outputs 0..1.
 * Gains are in "throttle fraction per deg/s", so they are small.
 */
#ifndef CONTROL_H
#define CONTROL_H

/* ---- gains (start here, then tune) ---------------------------------- */
#define KP_ANGLE  0.0f     /* outer loop; 0 = rate loop only, for the first tests */
#define KP_R      0.002f   /* roll / pitch rate P */
#define KI_R      0.0f
#define KD_R      0.0f
#define KP_Y      0.002f   /* yaw rate P */
#define KI_Y      0.0f

#define RATE_SP_MAX   200.0f   /* deg/s, clamp on the outer loop's output        */
#define I_MAX         0.25f    /* cap on each I term (fraction of full throttle) */
#define THR_I_RESET   0.06f    /* below this throttle the integrators are held at 0 */
#define MOTOR_IDLE    0.05f    /* lowest output while armed                      */

/* Run both loops and the mixer once. Call every control step while armed.
 * m[0..3] = M1 front-left, M2 front-right, M3 back-left, M4 back-right (0..1). */
void control_update(float dt, float thr,
                    float roll_sp, float pitch_sp, float yaw_rate_sp,  /* deg, deg, deg/s */
                    float roll, float pitch,                           /* deg   (Kalman)  */
                    float gx, float gy, float gz,                      /* deg/s (gyro - bias) */
                    float m[4]);

/* Zero the integrators and stored errors. Call every step while disarmed. */
void control_reset(void);

#endif /* CONTROL_H */
