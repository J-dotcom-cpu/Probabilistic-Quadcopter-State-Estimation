/*
 * kalman.h - 9-state Kalman filter (Thrun notation: R = process noise,
 * Q = measurement noise).
 * State mu:      phi, theta, psi, p, q, r, bx, by, bz
 * Measurement z: phi_acc, theta_acc (rad), gx, gy, gz (rad/s)
 */
#ifndef KALMAN_H
#define KALMAN_H

typedef struct{
    float mu [9];
    float Sigma[9][9];
}kalman_t;

void kalman_init(kalman_t *k);
void Kalman_filter(kalman_t *k, const float z[5], float dt);

#endif /* KALMAN_H */