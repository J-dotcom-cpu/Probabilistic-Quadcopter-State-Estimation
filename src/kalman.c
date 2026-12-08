#include "kalman.h"
#include "mpu6500.h"
#include "tm4c123gh6pm.h"
#include "arm_math.h"


#define DT0  0.001f   /* nominal 1 kHz step; replaced by the measured dt every loop */


float matrix_A[9][9] = {
/*           phi   th    psi   p     q     r     bx    by    bz   */
/* phi */  { 1.0f, 0.0f, 0.0f, DT0,  0.0f, 0.0f, 0.0f, 0.0f, 0.0f },
/* th  */  { 0.0f, 1.0f, 0.0f, 0.0f, DT0,  0.0f, 0.0f, 0.0f, 0.0f },
/* psi */  { 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, DT0,  0.0f, 0.0f, 0.0f },
/* p   */  { 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },
/* q   */  { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f },
/* r   */  { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f },
/* bx  */  { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f },
/* by  */  { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f },
/* bz  */  { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f },
};
float matrix_C[5][9] = {
/*              phi   th    psi   p     q     r     bx    by    bz   */
/* phi_acc */ { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },
/* th_acc  */ { 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f },
/* gx      */ { 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f },
/* gy      */ { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f },
/* gz      */ { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f },
};
/* Measurement noise covariance (Thrun's Q): covariance of delta_t in z = C x + delta.
   Order: phi_acc, theta_acc, gx, gy, gz.  Units: rad^2 (angles), (rad/s)^2 (gyros).
   Gyro entries as measured on the desk.
   Accel-angle entries: in the air the accelerometer angle is NOT the tilt. Motor vibration
   shakes it by tens of degrees, and while the drone speeds up sideways it reads close to
   level whatever the tilt. 1.2e-5 made the angle follow the accelerometer within 35 ms;
   1e-2 makes it follow over about 0.9 s, so the gyro carries the angle in between
   (measured with this file on a PC: time constant 35 ms -> 918 ms). */

static float Q[5][5] = {
    { 1e-2f,   0,       0,         0,         0         },
    { 0,       1e-2f,   0,         0,         0         },
    { 0,       0,       9.924e-7f, 0,         0         },
    { 0,       0,       0,         9.529e-7f, 0         },
    { 0,       0,       0,         0,         1.065e-6f },
};

/* Process noise covariance (Thrun's R), diagonal, for dt = 1 ms.
   Order: phi, theta, psi, p, q, r, bx, by, bz */
   //This will be tuned manually
static float R[9][9] = {
    { 1e-8f, 0, 0, 0, 0, 0, 0, 0, 0 },          /* phi:   integration error           */
    { 0, 1e-8f, 0, 0, 0, 0, 0, 0, 0 },          /* theta                               */
    { 0, 0, 1e-8f, 0, 0, 0, 0, 0, 0 },          /* psi                                 */
    { 0, 0, 0, 4e-4f, 0, 0, 0, 0, 0 },          /* p: alpha ~20 rad/s^2 -> (0.02)^2    */
    { 0, 0, 0, 0, 4e-4f, 0, 0, 0, 0 },          /* q                                   */
    { 0, 0, 0, 0, 0, 2.5e-5f, 0, 0, 0 },        /* r: alpha ~5 rad/s^2 -> (0.005)^2    */
    { 0, 0, 0, 0, 0, 0, 1e-11f, 0, 0 },         /* bx: drift 0.001 rad/s per 100 s     */
    { 0, 0, 0, 0, 0, 0, 0, 1e-11f, 0 },         /* by                                  */
    { 0, 0, 0, 0, 0, 0, 0, 0, 1e-12f },         /* bz: held tight (unobservable)       */
};
#define N_MEAS     5
#define N_INIT  1000          /* samples to average (~1 s at 1 kHz; longer if your loop is slower) */

static const float SIGMA0_DIAG[9] = {
    1e-3f,   /* phi:   accel average, about +/-2 deg   (0.035 rad)^2              */
    1e-3f,   /* theta                                                             */
    1e-6f,   /* psi:   defined as 0, tiny                                         */
    1e-4f,   /* p:     still at start-up, about +/-0.01 rad/s                     */
    1e-4f,   /* q                                                                 */
    1e-4f,   /* r                                                                 */
    4e-6f,   /* bx:    start-up average, about +/-0.002 rad/s                     */
    4e-6f,   /* by                                                                */
    4e-6f,   /* bz                                                                */
};

void kalman_init(kalman_t *k)
{
    float sum[N_MEAS] = {0};
    float z[N_MEAS];

    for (int n = 0; n < N_INIT; n++) {
        read_z(z);
        for (int i = 0; i < N_MEAS; i++) sum[i] += z[i];
        for (volatile int d = 0; d < 2000; d++) { }
    }

    k->mu[0] = sum[0] / N_INIT;
    k->mu[1] = sum[1] / N_INIT;
    k->mu[2] = 0.0f;
    k->mu[3] = 0.0f;
    k->mu[4] = 0.0f;
    k->mu[5] = 0.0f;
    k->mu[6] = sum[2] / N_INIT;
    k->mu[7] = sum[3] / N_INIT;
    k->mu[8] = sum[4] / N_INIT;

    for (int i = 0; i < 9; i++)
        for (int j = 0; j < 9; j++)
            k->Sigma[i][j] = (i == j) ? SIGMA0_DIAG[i] : 0.0f;
}
/* one measurement: zm = mu[a] (+ mu[b] if b >= 0) + noise of variance qm */
static void update_one(kalman_t *k, int a, int b, float zm, float qm)
{
    float u[9], K[9];

    /* ---- line 4: Kalman gain  K = Sigma c^T (c Sigma c^T + q)^-1 ---- */
    for (int i = 0; i < 9; i++)
        u[i] = k->Sigma[i][a] + (b >= 0 ? k->Sigma[i][b] : 0.0f);   /* Sigma c^T */
    float s = u[a] + (b >= 0 ? u[b] : 0.0f) + qm;                    /* c Sigma c^T + q */
    float inv_s = 1.0f / s;
    for (int i = 0; i < 9; i++)
        K[i] = u[i] * inv_s;

    /* ---- line 5: mu = mu + K (z - c mu) ---- */
    float y = zm - k->mu[a] - (b >= 0 ? k->mu[b] : 0.0f);
    for (int i = 0; i < 9; i++)
        k->mu[i] += K[i] * y;

    /* ---- line 6: Sigma = (I - K c) Sigma = Sigma - K (c Sigma) = Sigma - K u^T ---- */
    for (int i = 0; i < 9; i++)
        for (int j = i; j < 9; j++) {
            float v = k->Sigma[i][j] - K[i] * u[j];
            k->Sigma[i][j] = v;
            k->Sigma[j][i] = v;
        }
}
void Kalman_filter(kalman_t *k, const float z[5], float dt)
{
    /* mu = A * mu */
    for (int i = 0; i < 3; i++) k->mu[i] += dt * k->mu[i + 3];
    /* Sigma = A * Sigma * A^T + R */
    for (int i = 0; i < 3; i++){ /* A * ...   : row i += dt * row i+3 */
        for (int j = 0; j < 9; j++){
            k->Sigma[i][j] += dt * k->Sigma[i + 3][j];
        }
    }                 
    for (int i = 0; i < 9; i++){ /* ... * A^T : col j += dt * col j+3 */
        for (int j = 0; j < 3; j++){
            k->Sigma[i][j] += dt * k->Sigma[i][j + 3];
        }
    }                 
    for (int i = 0; i < 9; i++){                 /* R is diagonal */
        k->Sigma[i][i] += R[i][i] * (dt / DT0);
    }
    update_one(k, 0, -1, z[0], Q[0][0]);   /* phi_acc   = phi   */
    update_one(k, 1, -1, z[1], Q[1][1]);   /* theta_acc = theta */
    update_one(k, 3,  6, z[2], Q[2][2]);   /* gx = p + bx       */
    update_one(k, 4,  7, z[3], Q[3][3]);   /* gy = q + by       */
    update_one(k, 5,  8, z[4], Q[4][4]);   /* gz = r + bz       */
}
