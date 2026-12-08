/*
 * mpu6500.c - MPU-6500 / MPU-9250 over SPI (SSI0), register level.
 * Moved here from main.c; same register settings as the noise logger.
 */
#include <math.h>
#include "tm4c123gh6pm.h"
#include "mpu6500.h"

#define ACCEL_SCALE  (1.0f / 8192.0f)                  /* g per count     (+-4 g)     */
#define GYRO_SCALE   ((3.14159265f / 180.0f) / 65.5f)   /* rad/s per count (+-500 dps) */

#define CS_LOW()   (GPIO_PORTA_DATA_R &= ~0x08u)
#define CS_HIGH()  (GPIO_PORTA_DATA_R |=  0x08u)

static void delay_loops(volatile uint32_t n) { while (n--) { } }

void spi0_init(void)
{
    SYSCTL_RCGCSSI_R  |= 0x01u;                       /* power SSI0   */
    SYSCTL_RCGCGPIO_R |= 0x01u;                       /* power port A */
    while ((SYSCTL_PRSSI_R  & 0x01u) == 0u) { }
    while ((SYSCTL_PRGPIO_R & 0x01u) == 0u) { }

    GPIO_PORTA_AFSEL_R |=  0x34u;                     /* PA2, PA4, PA5 -> SSI0      */
    GPIO_PORTA_AFSEL_R &= ~0x08u;                     /* PA3 -> plain GPIO (CS)     */
    GPIO_PORTA_PCTL_R   = (GPIO_PORTA_PCTL_R & 0xFF0000FFu) | 0x00220200u;
    GPIO_PORTA_AMSEL_R &= ~0x3Cu;
    GPIO_PORTA_DEN_R   |=  0x3Cu;
    GPIO_PORTA_PUR_R   |=  0x10u;                     /* MISO pull-up               */
    GPIO_PORTA_DATA_R  |=  0x08u;                     /* CS high first: deselected  */
    GPIO_PORTA_DIR_R   |=  0x08u;

    SSI0_CR1_R  = 0x00u;                              /* disable, master            */
    SSI0_CC_R   = 0x0u;                               /* system clock (80 MHz)      */
    SSI0_CPSR_R = 80u;                                /* 80 MHz / 80 = 1 MHz: the
                                                         chip allows 1 MHz max for
                                                         register writes            */
    SSI0_CR0_R  = 0x00C7u;                            /* SCR 0, SPH 1, SPO 1 (mode 3),
                                                         Freescale SPI, 8-bit       */
    SSI0_CR1_R  = 0x02u;                              /* enable                     */
}

static uint8_t spi_xfer(uint8_t b)
{
    while ((SSI0_SR_R & 0x02u) == 0u) { }             /* TX FIFO not full  */
    SSI0_DR_R = b;
    while ((SSI0_SR_R & 0x04u) == 0u) { }             /* RX FIFO not empty */
    return (uint8_t)(SSI0_DR_R & 0xFFu);
}

void mpu_write(uint8_t reg, uint8_t value)
{
    CS_LOW();
    (void)spi_xfer(reg & 0x7Fu);                      /* bit 7 = 0: write */
    (void)spi_xfer(value);
    CS_HIGH();
    delay_loops(40);                                  /* CS-high time */
}

uint8_t mpu_read(uint8_t reg)
{
    CS_LOW();
    (void)spi_xfer(reg | 0x80u);                      /* bit 7 = 1: read */
    uint8_t v = spi_xfer(0x00u);
    CS_HIGH();
    delay_loops(40);
    return v;
}

void mpu_burst_read(uint8_t reg, uint8_t *buf, uint8_t count)
{
    CS_LOW();
    (void)spi_xfer(reg | 0x80u);
    for (uint8_t i = 0; i < count; i++) buf[i] = spi_xfer(0x00u);
    CS_HIGH();
    delay_loops(40);
}

bool imu_init(uint8_t *who)
{
    mpu_write(MPU6500_PWR_MGMT_1, 0x80u);             /* device reset          */
    delay_loops(800000u);                             /* ~100 ms at 80 MHz     */
    mpu_write(MPU6500_SIGNAL_PATH_RESET, 0x07u);      /* datasheet: also reset the
                                                         signal paths over SPI */
    delay_loops(800000u);
    mpu_write(MPU6500_PWR_MGMT_1, 0x01u);             /* wake, best clock      */
    mpu_write(MPU6500_USER_CTRL, 0x10u);              /* I2C_IF_DIS: SPI only  */

    uint8_t id = mpu_read(MPU6500_WHO_AM_I);
    if (who) *who = id;
    if (id != MPU6500_ID && id != MPU9250_ID) return false;

    mpu_write(MPU6500_CONFIG,        0x03u);          /* gyro DLPF 41 Hz (what Q was
                                                         measured with). 0x02 = 92 Hz,
                                                         less lag: re-measure Q then */
    mpu_write(MPU6500_SMPLRT_DIV,    0x00u);          /* 1 kHz                 */
    mpu_write(MPU6500_GYRO_CONFIG,   0x08u);          /* +-500 dps             */
    mpu_write(MPU6500_ACCEL_CONFIG,  0x08u);          /* +-4 g                 */
    mpu_write(MPU6500_ACCEL_CONFIG2, 0x05u);          /* accel DLPF 10 Hz: less vibration */

    /* Sensor registers may be read at up to 20 MHz; use 4 MHz (80 MHz / 20). */
    SSI0_CR1_R &= ~0x02u;
    SSI0_CPSR_R = 20u;
    SSI0_CR1_R |=  0x02u;
    return true;
}

void read_z(float z[5])
{
    uint8_t pl[14];
    int16_t v[7];

    mpu_burst_read(MPU6500_ACCEL_XOUT_H, pl, 14);
    for (int k = 0; k < 7; k++)                       /* high byte first, then cast */
        v[k] = (int16_t)(((uint16_t)pl[2 * k] << 8) | pl[2 * k + 1]);

    float ax = v[0] * ACCEL_SCALE, ay = v[1] * ACCEL_SCALE, az = v[2] * ACCEL_SCALE;
    z[0] = ROLL_SIGN  * atan2f(ay, az);                         /* phi_acc   [rad]   */
    z[1] = PITCH_SIGN * atan2f(-ax, sqrtf(ay * ay + az * az));  /* theta_acc [rad]   */
    z[2] = ROLL_SIGN  * v[4] * GYRO_SCALE;                      /* gx        [rad/s] */
    z[3] = PITCH_SIGN * v[5] * GYRO_SCALE;                      /* gy        [rad/s] */
    z[4] = YAW_SIGN   * v[6] * GYRO_SCALE;                      /* gz        [rad/s] */
}