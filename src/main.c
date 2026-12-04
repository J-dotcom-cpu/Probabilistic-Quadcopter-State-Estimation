#include "stdint.h"
#include "tm4c123gh6pm.h"
#include "uart.h"
#include "i2c.h"
#include "mpu6500.h"
#include "delay.h"
#include "pwm.h"
#include "stdio.h"
#include <math.h>

volatile uint32_t time_since_boot = 0;   // ms, ++ in SysTick_Handler
volatile uint32_t last_rc_ms = 0;        // for the failsafe below
volatile int controllerX, controllerY, controllerZ, controllerR;
volatile int ArmMotors = 0;

// int Read_MPU_ADDR(void){}

#define ACCEL_SCALE  (1.0f / 8192.0f)                  /* g per count     (±4 g)   */
#define GYRO_SCALE   ((3.14159265f / 180.0f) / 65.5f)   /* rad/s per count (±500 dps) */
#define TEMP_SCALE   (1.0f / 333.87f)                  /* °C per count                 */
#define TEMP_OFFSET  21.0f                             /* °C         */

float Z[5] = {1.0f,1.0f,1.0f,1.0f,1.0f};
float Noise_Sample[7];

/* ---- shared with mav.c --------------------------------------------- */
volatile uint32_t time_since_boot = 0;   /* ms; increment it in SysTick_Handler (1 kHz) */
volatile uint32_t last_rc_ms = 0;        /* set by mav.c on every MANUAL_CONTROL        */
volatile int controllerX, controllerY, controllerZ, controllerR;   /* sticks, from QGC  */
volatile int ArmMotors = 0;
/* Failsafe, for the flight loop:
 *   if (ArmMotors && time_since_boot - last_rc_ms > 500) ArmMotors = 0;            */

void mpu_write(uint8_t addr, uint8_t data){
    GPIO_PORTA_DATA_R &= ~0x08;
    while((SSI0_SR_R & 0x02u) == 0) { }
    SSI0_DR_R = addr & 0x7Fu;
    while((SSI0_SR_R & 0x04u)== 0){ }
    (void)SSI0_DR_R;
    while((SSI0_SR_R & 0x02u) == 0) { }
    SSI0_DR_R = data;
    while((SSI0_SR_R & 0x04u)== 0){ }
    (void)SSI0_DR_R;
    GPIO_PORTA_DATA_R |= 0x08;
    for (volatile int i = 0; i < 10; i++) { }   /* brief CS-high time */
}

uint8_t mpu_read(uint8_t addr){
    uint8_t result;
    GPIO_PORTA_DATA_R &= ~0x08;
    while((SSI0_SR_R & 0x02u) == 0){ }
    SSI0_DR_R = addr | 0x80u;
    while ((SSI0_SR_R & 0x04u) == 0u) { }
    (void)SSI0_DR_R; 
    while ((SSI0_SR_R & 0x02u) == 0u) { }
    SSI0_DR_R = 0x00u;
    while((SSI0_SR_R & 0x04u) == 0){ }
    result =  (uint8_t)(SSI0_DR_R & 0xFFu); // SSI0 is a 32 bit register
    GPIO_PORTA_DATA_R |= 0x08;
    for (volatile int i = 0; i < 10; i++) { }   /* brief CS-high time */
    return result;
}

void mpu_burst_read(uint8_t addr, uint8_t *buf, uint8_t count){
    int i = 0;
    GPIO_PORTA_DATA_R &= ~0x08;
    while((SSI0_SR_R & 0x02u) == 0u){ }
    SSI0_DR_R = addr | 0x80u;
    while ((SSI0_SR_R & 0x04u) == 0u) { }
    (void)SSI0_DR_R;
    while(i < count){ 
        while ((SSI0_SR_R & 0x02u) == 0u) { }
        SSI0_DR_R = 0x00u;
        while((SSI0_SR_R & 0x04u) == 0){ }
        buf[i] =  (uint8_t)(SSI0_DR_R & 0xFFu); // SSI0 is a 32 bit register
        i++;
    }
    GPIO_PORTA_DATA_R |= 0x08;
    for (volatile int i = 0; i < 10; i++) { }
 }

void read_z(float z[5])
{
    uint8_t pl[14];
    int16_t v[7];

    mpu_burst_read(0x3B, pl, 14);
    for (int k = 0; k < 7; k++)                         /* high byte first, then cast */
        v[k] = (int16_t)(((uint16_t)pl[2 * k] << 8) | pl[2 * k + 1]);

    float ax = v[0] * ACCEL_SCALE, ay = v[1] * ACCEL_SCALE, az = v[2] * ACCEL_SCALE;
    z[0] = atan2f(ay, az);                              /* phi_acc   [rad]   */
    z[1] = atan2f(-ax, sqrtf(ay * ay + az * az));       /* theta_acc [rad]   */
    z[2] = v[4] * GYRO_SCALE;                           /* gx        [rad/s] */
    z[3] = v[5] * GYRO_SCALE;                           /* gy        [rad/s] */
    z[4] = v[6] * GYRO_SCALE;                           /* gz        [rad/s] */
}


int main(void)
{
    /* =================== UART0: PA0 = RX, PA1 = TX, 115200 baud ======== */
    SYSCTL_RCGCUART_R |= 0x01u;                       /* power UART0 */
    SYSCTL_RCGCGPIO_R |= 0x01u;                       /* power port A */
    while ((SYSCTL_PRUART_R & 0x01u) == 0u) { }
    while ((SYSCTL_PRGPIO_R & 0x01u) == 0u) { }

    GPIO_PORTA_AFSEL_R |= 0x03u;                      /* PA0, PA1 -> peripheral */
    GPIO_PORTA_PCTL_R   = (GPIO_PORTA_PCTL_R & 0xFFFFFF00u) | 0x00000011u;  /* UART0 */
    GPIO_PORTA_DEN_R   |=  0x03u;
    GPIO_PORTA_AMSEL_R &= ~0x03u;

    UART0_CTL_R &= ~0x01u;                            /* disable while configuring */
    UART0_IBRD_R = 8u;                                /* 16 MHz / (16 x 115200) = 8.6806 */
    UART0_FBRD_R = 44u;                               /* round(0.6806 x 64) */
    UART0_LCRH_R = 0x70u;                             /* 8 bits, FIFO on (after IBRD/FBRD) */
    UART0_CC_R   = 0x0u;                              /* system clock */
    UART0_CTL_R  = 0x301u;                            /* enable UART, TX, RX */

    /*SPI PROTOCOL*/
    SYSCTL_RCGCSSI_R |= 0x01u; /*power SSI0*/ /*We use PA2,3,4,5 PORT A ALREADY POWERED*/
    while((SYSCTL_PRSSI_R & 0x01u) == 0u){ }

    GPIO_PORTA_AFSEL_R |= 0x34u;
    GPIO_PORTA_AFSEL_R &= ~0x08u; // undoes the reset default: PA3 comes out of reset set up for SSI, and this line gives it back to GPIO.
    GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & 0xFF0000FFu) | 0x00220200u; // 0x2 = SSI
    GPIO_PORTA_DEN_R |= 0x3Cu; 
    GPIO_PORTA_PUR_R |= 0x10u;
    GPIO_PORTA_DATA_R |= 0x08u; /* PA3 high first: IMU deselected */
    GPIO_PORTA_DIR_R |= 0x08u; // only for port A3 which we drive manually 

    SSI0_CR1_R  = 0x00u;
    SSI0_CC_R   = 0x0u;
    SSI0_CPSR_R = 16u;
    SSI0_CR0_R  = 0x00C7u;
    SSI0_CR1_R  = 0x02u;

    const char hex[] = "0123456789ABCDEF";

    /*GYRO CONFIG*/
    int g_addr = 0x1B; //GYRO CONFIG ADDR
    /*ACCELEROMETER CONFIG*/
    int a_addr = 0x1C;

    /*Bit rate generation*/
    //SSI0_CPSR_R = 16; // Even prescale value CPSDVSR; range from 2-254. Serial bit rate
    //SSI0_CR0_R = 1 + SCR ; // CLCK further divided by value from 1 to 256. 
    // frequency = SysClk/ (CPSDVSR * (1 + SCR))
    // for master mode the system/piosc clock must be at least 2* SSInClk
    
    //CPU TO FIFO: PARALLEL DATA WRITTEN PRIOR TO SERIAL CONVERSION THROUGH SSINTX PIN 
    // FIFO (16 BIT WIDE AND 8 DEPTH) TO CPU : READ. SERIAL DATA IS READ FIRST PRIOR TO PARALLEL LOADING
    //SSI0_CR0_R = FRF; // SELECT FRAME FORMAT ; We use Freescale SPI


    // start communication with MPU

    /*MPU CONFIG*/
    mpu_write(0x6B, 0x80);
    for (volatile uint32_t i = 0; i < 200000u; i++) { }   /* ~100 ms: let the reset finish */
    mpu_write(0x6B, 0x01);
    mpu_write(0x6A, 0x10);   /* USER_CTRL:     I2C_IF_DIS, SPI only                  */
    mpu_write(0x1A, 0x03);   /* CONFIG:        gyro DLPF 41 Hz, FSYNC off            */
    mpu_write(0x19, 0x00);   /* SMPLRT_DIV:    1 kHz / (1 + 0) = 1 kHz               */
    mpu_write(0x1B, 0x08);   /* GYRO_CONFIG:   ±500 dps (FS_SEL = 01), FCHOICE_B = 00 */
    mpu_write(0x1C, 0x08);   /* ACCEL_CONFIG:  ±4 g (FS_SEL = 01)                    */
    mpu_write(0x1D, 0x03);   /* ACCEL_CONFIG2: accel DLPF 41 Hz, ACCEL_FCHOICE_B = 0 */

    while(1){
        uint8_t pl[14];
        int16_t v[7];

        mpu_burst_read(0x3B, pl, 14);
        for (int k = 0; k < 7; k++) {                   /* high byte first, then cast */    
            v[k] = (int16_t)(((uint16_t)pl[2 * k] << 8) | pl[2 * k + 1]);
        }

        Noise_Sample[0] = v[0] * ACCEL_SCALE;                 /* ax   [g]     */
        Noise_Sample[1] = v[1] * ACCEL_SCALE;                 /* ay   [g]     */
        Noise_Sample[2] = v[2] * ACCEL_SCALE;                 /* az   [g]     */
        Noise_Sample[3] = v[3] * TEMP_SCALE + TEMP_OFFSET;    /* temp [°C]    */
        Noise_Sample[4] = v[4] * GYRO_SCALE;                  /* gx   [rad/s] */
        Noise_Sample[5] = v[5] * GYRO_SCALE;                  /* gy   [rad/s] */
        Noise_Sample[6] = v[6] * GYRO_SCALE;                  /* gz   [rad/s] */

        float ax = Noise_Sample[0], ay = Noise_Sample[1], az = Noise_Sample[2];
        Z[0] = atan2f(ay, az); 
        Z[1] = atan2f(-ax, sqrtf(ay * ay + az * az));
        Z[2] = Noise_Sample[4];
        Z[3] = Noise_Sample[5];
        Z[4] = Noise_Sample[6];

        int32_t out[6];

        for (int k = 0; k < 5; k++) out[k] = (int32_t)(Z[k] * 1e6f);
        out[5] = (int32_t)(Noise_Sample[3] * 100.0f);

        for (int k = 0; k < 6; k++) {
            char d[11];                                       /* int32: up to 10 digits */
            int  n = 0;
            int32_t x = out[k];

            if (x < 0) {
                while ((UART0_FR_R & 0x20u) != 0u) { }
                UART0_DR_R = '-';
                x = -x;
            }
            do { d[n++] = (char)('0' + (x % 10)); x /= 10; } while (x != 0);
            while (n > 0) {
                while ((UART0_FR_R & 0x20u) != 0u) { }
                UART0_DR_R = (uint8_t)d[--n];
            }
            while ((UART0_FR_R & 0x20u) != 0u) { }
            UART0_DR_R = (k < 5) ? ',' : '\r';                /* commas between, CR at the end */
        }
        while ((UART0_FR_R & 0x20u) != 0u) { }
        UART0_DR_R = '\n';

        for(int i= 0; i < 300000;i++);
    }
}


