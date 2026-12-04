/*
 * mpu6500.h - MPU-6500 / MPU-9250 over SPI (SSI0), register level
 *
 * Wiring on the QFC board (LaunchPad -> IMU):
 *   PA2 SSI0Clk -> SCL/SCLK     PA3 GPIO (chip select) -> NCS
 *   PA4 SSI0Rx  <- AD0/SDO      PA5 SSI0Tx  -> SDA/SDI
 *   PD2 <- INT (not used yet)   VCC = 3.3 V from J1-1
 */
#ifndef MPU6500_H
#define MPU6500_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Registers ------------------------------------------------------ */
#define MPU6500_SMPLRT_DIV        0x19
#define MPU6500_CONFIG            0x1A    /* gyro DLPF                      */
#define MPU6500_GYRO_CONFIG       0x1B
#define MPU6500_ACCEL_CONFIG      0x1C
#define MPU6500_ACCEL_CONFIG2     0x1D    /* accel DLPF                     */
#define MPU6500_ACCEL_XOUT_H      0x3B    /* 14 bytes: AX AY AZ TEMP GX GY GZ */
#define MPU6500_SIGNAL_PATH_RESET 0x68
#define MPU6500_USER_CTRL         0x6A
#define MPU6500_PWR_MGMT_1        0x6B
#define MPU6500_WHO_AM_I          0x75

#define MPU6500_ID                0x70    /* MPU-6500 */
#define MPU9250_ID                0x71    /* MPU-9250 */

/* ---- Axis signs ----------------------------------------------------- */
/* Change one of these to -1.0f if that row of the props-off test comes out
 * backwards. Each one flips the accelerometer angle AND the gyro of that
 * axis together, so the Kalman filter stays consistent.                  */
#define ROLL_SIGN   ( 1.0f)
#define PITCH_SIGN  ( -1.0f)
#define YAW_SIGN    ( -1.0f)

/* SSI0 + PA2..PA5. Leaves PA0/PA1 (UART0) alone. */
void spi0_init(void);

void    mpu_write(uint8_t reg, uint8_t value);
uint8_t mpu_read(uint8_t reg);
void    mpu_burst_read(uint8_t reg, uint8_t *buf, uint8_t count);

/* Reset, check WHO_AM_I, set ranges and filters, then speed SPI up for reads.
 * Returns false if WHO_AM_I is not 0x70 or 0x71 (wiring / chip problem).
 * who (optional) receives the WHO_AM_I value.                              */
bool imu_init(uint8_t *who);

/* Burst-read the sensor and fill the Kalman measurement vector:
 * z[0..4] = phi_acc, theta_acc (rad), gx, gy, gz (rad/s). */
void read_z(float z[5]);

#endif /* MPU6500_H */