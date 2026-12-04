/*
 * pwm.c - four ESC outputs on PWM0, register level (see pwm.h for pins)
 *
 * Clock: 80 MHz system clock / 32 = 2.5 MHz PWM clock -> 0.4 us per count.
 * Count-down mode: output goes low at LOAD and high when the counter passes
 * CMP, so the high time is (CMP + 1) counts.
 */

 #include "pwm.h"


#define PWM_CLK_HZ     2500000u
#define COUNTS_PER_US  (PWM_CLK_HZ / 1000000.0f)        /* 2.5 */
#define PERIOD_COUNTS  (PWM_CLK_HZ / PWM_FREQ_HZ)        /* 6250 at 400 Hz */

float mapf(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

static uint32_t us_to_cmp(float us)
{
    if (us < PPM_MIN) us = PPM_MIN;
    if (us > PPM_MAX) us = PPM_MAX;
    uint32_t c = (uint32_t)(us * COUNTS_PER_US + 0.5f);
    return c - 1u;
}

int initPPM(void)
{
    SYSCTL_RCGCPWM_R  |= 0x01u;                       /* power PWM0   */
    SYSCTL_RCGCGPIO_R |= 0x02u;                       /* power port B */
    while ((SYSCTL_PRPWM_R  & 0x01u) == 0u) { }
    while ((SYSCTL_PRGPIO_R & 0x02u) == 0u) { }

    GPIO_PORTB_AFSEL_R |= 0xF0u;                      /* PB4..PB7 -> PWM */
    GPIO_PORTB_PCTL_R   = (GPIO_PORTB_PCTL_R & 0x0000FFFFu) | 0x44440000u;   /* 4 = M0PWMn */
    GPIO_PORTB_AMSEL_R &= ~0xF0u;
    GPIO_PORTB_DEN_R   |= 0xF0u;

    /* PWM clock = system clock / 32 (USEPWMDIV = 1, PWMDIV = 4) */
    SYSCTL_RCC_R = (SYSCTL_RCC_R & ~0x001E0000u) | 0x00100000u | (0x4u << 17);

    PWM0_0_CTL_R = 0u;                                /* generator 0 off, count-down */
    PWM0_1_CTL_R = 0u;                                /* generator 1 off, count-down */
    PWM0_0_GENA_R = 0x0C8u;                           /* low at LOAD, high at CMPA down */
    PWM0_0_GENB_R = 0xC08u;                           /* low at LOAD, high at CMPB down */
    PWM0_1_GENA_R = 0x0C8u;
    PWM0_1_GENB_R = 0xC08u;
    PWM0_0_LOAD_R = PERIOD_COUNTS - 1u;
    PWM0_1_LOAD_R = PERIOD_COUNTS - 1u;

    writePPMAllOff();                                 /* 1000 us before anything is enabled */

    PWM0_0_CTL_R |= 0x01u;                            /* start both generators */
    PWM0_1_CTL_R |= 0x01u;
    PWM0_ENABLE_R |= 0x0Fu;                           /* M0PWM0..3 to the pins */
    return 0;
}

static void write_us(const float us[4])
{
    PWM0_0_CMPA_R = us_to_cmp(us[0]);                 /* M1 FL  PB6 */
    PWM0_0_CMPB_R = us_to_cmp(us[1]);                 /* M2 FR  PB7 */
    PWM0_1_CMPA_R = us_to_cmp(us[2]);                 /* M3 BL  PB4 */
    PWM0_1_CMPB_R = us_to_cmp(us[3]);                 /* M4 BR  PB5 */
}

void writePPMAllOff(void)
{
    const float off[4] = { PPM_MIN, PPM_MIN, PPM_MIN, PPM_MIN };
    write_us(off);
}

void updateMotorsAll(float *values)
{
    float us[4];
    for (int i = 0; i < 4; i++) {
        float v = values[i];
        if (v < MIN_MOTOR_OUT) v = MIN_MOTOR_OUT;
        if (v > MAX_MOTOR_OUT) v = MAX_MOTOR_OUT;
        us[i] = mapf(v, MIN_MOTOR_OUT, MAX_MOTOR_OUT, PPM_MIN, PPM_MAX);
    }
    write_us(us);
}