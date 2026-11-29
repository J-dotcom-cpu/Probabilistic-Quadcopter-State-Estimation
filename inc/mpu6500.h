/*
 * mpu6500.h - MPU-6500 gyro + accelerometer interface (over I2C0)
 *
 * Register addresses and values are from the InvenSense MPU-6500 register
 * map. You implement the functions in src/mpu6500.c using i2c.h.
 *
 * Wiring: VCC -> 3.3 V, GND -> GND, SCL -> PB2, SDA -> PB3,
 *         AD0/SDO -> GND (address 0x68), NCS -> 3.3 V (forces I2C mode)
 */
#ifndef MPU6500_H
#define MPU6500_H

#include <stdint.h>
#include <stdbool.h>

/* ---- I2C address ---------------------------------------------------- */
#define MPU6500_ADDR            0x68    /* AD0 low; 0x69 if AD0 high      */

/* ---- Registers ------------------------------------------------------ */
#define MPU6500_SMPLRT_DIV      0x19    /* sample rate divider            */
#define MPU6500_CONFIG          0x1A    /* gyro low-pass filter (DLPF)    */
#define MPU6500_GYRO_CONFIG     0x1B    /* gyro full-scale range          */
#define MPU6500_ACCEL_CONFIG    0x1C    /* accel full-scale range         */
#define MPU6500_ACCEL_CONFIG2   0x1D    /* accel low-pass filter          */
#define MPU6500_INT_PIN_CFG     0x37
#define MPU6500_INT_ENABLE      0x38
#define MPU6500_INT_STATUS      0x3A
#define MPU6500_ACCEL_XOUT_H    0x3B    /* start of 14-byte data block:   */
                                        /* AX AY AZ TEMP GX GY GZ (H,L)   */
#define MPU6500_TEMP_OUT_H      0x41
#define MPU6500_GYRO_XOUT_H     0x43
#define MPU6500_USER_CTRL       0x6A
#define MPU6500_PWR_MGMT_1      0x6B
#define MPU6500_PWR_MGMT_2      0x6C
#define MPU6500_WHO_AM_I        0x75

/* ---- Values --------------------------------------------------------- */
#define MPU6500_WHO_AM_I_VALUE  0x70    /* 0x71 = MPU9250, 0x68 = MPU6050 */
#define MPU6500_PWR_RESET       0x80    /* write to PWR_MGMT_1, wait 100 ms */
#define MPU6500_PWR_CLK_AUTO    0x01    /* wake up, best clock source     */

#define MPU6500_DLPF_41HZ       0x03    /* for CONFIG and ACCEL_CONFIG2   */
#define MPU6500_GYRO_FS_500DPS  0x08    /* GYRO_CONFIG bits [4:3] = 01    */
#define MPU6500_ACCEL_FS_4G     0x08    /* ACCEL_CONFIG bits [4:3] = 01   */

/* ---- Scale factors (must match the ranges above) -------------------- */
#define MPU6500_GYRO_LSB_PER_DPS  65.5f   /* +-500 deg/s */
#define MPU6500_ACCEL_LSB_PER_G   8192.0f /* +-4 g       */
/* Temperature (deg C) = raw / 333.87 + 21.0 */

/* ---- Data types ----------------------------------------------------- */
typedef struct {            /* raw signed 16-bit readings (big-endian H,L) */
    int16_t ax, ay, az;
    int16_t temp;
    int16_t gx, gy, gz;
} mpu6500_raw_t;

typedef struct {            /* converted readings                          */
    float ax, ay, az;       /* g                                           */
    float gx, gy, gz;       /* deg/s, gyro offset already subtracted       */
    float temp_c;           /* deg C                                       */
} mpu6500_data_t;

typedef struct {            /* gyro offsets found by calibration (deg/s)   */
    float gx, gy, gz;
} mpu6500_offset_t;

/* ---- Functions ------------------------------------------------------ */

/* Read WHO_AM_I. Expect MPU6500_WHO_AM_I_VALUE (0x70). */
bool mpu6500_who_am_i(uint8_t *id);

/* Reset, wake up and configure ranges + filters.
 * Returns false if WHO_AM_I is wrong or any I2C transfer fails. */
bool mpu6500_init(void);

/* Burst-read the 14 bytes from ACCEL_XOUT_H into 'raw'. */
bool mpu6500_read_raw(mpu6500_raw_t *raw);

/* Convert raw counts to g, deg/s and deg C, subtracting gyro offsets. */
void mpu6500_convert(const mpu6500_raw_t *raw,
                     const mpu6500_offset_t *offset,
                     mpu6500_data_t *out);

/* Average 'samples' gyro readings while the sensor is perfectly still
 * and store the result in 'offset'. ~1000 samples is a good start. */
bool mpu6500_calibrate_gyro(uint16_t samples, mpu6500_offset_t *offset);

/* Burst-read the sensor (SPI) and fill the Kalman measurement vector:
 * z[0..4] = phi_acc, theta_acc (rad), gx, gy, gz (rad/s). In main.c. */
void read_z(float z[5]);

#endif /* MPU6500_H */