/*
 * control.h - cascaded attitude controller (outer angle P, inner rate PID) + X mixer
 *
 * Units: angles in deg, rates in deg/s, throttle and motor outputs 0..1.
 * The gains themselves are parameters (params.h): change them from QGC.
 */
#ifndef CONTROL_H
#define CONTROL_H

/* ---- default gains: used until you change them in QGC (then the saved
 *      EEPROM values win; set PARAM_RESET = 1 in QGC to come back here) ---- */
#define DEF_ANG_KP    0.0f     /* outer loop; 0 = rate loop only, for the first tuning   */
#define DEF_RATE_KP   1.0f     /* roll & pitch rate P, x1000: 1.0 = 0.001 per deg/s      */
#define DEF_RATE_KI   0.0f     /* roll & pitch rate I, x1000                              */
#define DEF_RATE_KD   0.0f     /* roll & pitch rate D, x1000                              */
#define DEF_YAW_KP    2.0f     /* yaw rate P, x1000                                       */
#define DEF_YAW_KI    0.0f
#define DEF_I_MAX     0.25f    /* cap on each I term (fraction of full throttle)          */

#define RATE_SP_MAX   200.0f   /* deg/s, clamp on the outer loop's output                 */
#define THR_I_RESET   0.30f    /* below this throttle the integrators are held at 0, so I
                                  cannot wind up while the drone sits on the ground.
                                  Keep it below the lift-off throttle (about 40-45 %).      */
#define MOTOR_IDLE    0.05f    /* lowest output while armed                               */
#define D_LPF_HZ      30.0f    /* low-pass on the D term: the gyro is noisy (see the logs) */
#define TPA_THR       0.20f    /* gains were tuned on the rig at about this throttle; above it
                                  the corrections are scaled down by TPA_THR / throttle      */
#define I_WINDOW_DEG  30.0f    /* I only builds up within this many degrees of the target
                                  angle. Was 10 for the rod, where the drone rested on a stop.
                                  In the air a steady push can hold the error above 10 deg,
                                  and I would then stay frozen instead of fixing it.        */

/* Run both loops and the mixer once. Call every control step while armed.
 * m[0..3] = M1 front-left, M2 front-right, M3 back-left, M4 back-right (0..1). */
void control_update(float dt, float thr,
                    float roll_sp, float pitch_sp, float yaw_rate_sp,  /* deg, deg, deg/s */
                    float roll, float pitch,                           /* deg   (Kalman)  */
                    float gx, float gy, float gz,                      /* deg/s (gyro - bias) */
                    float m[4]);

/* Zero the integrators and the D filter. Call every step while disarmed. */
void control_reset(void);

#endif /* CONTROL_H */