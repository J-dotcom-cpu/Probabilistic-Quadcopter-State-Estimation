/*
 * main.c - QFC flight loop, TM4C123 (EK-TM4C123GXL), register level
 *
 * Every 1 ms (SysTick):
 *   IMU -> Kalman filter -> arming / failsafe -> cascaded PID + mixer -> ESCs
 * plus MAVLink to the ESP32: heartbeat 1 Hz, attitude 50 Hz, loop time 1 Hz.
 *
 * BENCH_TEST = 1 (the default) is the props-off sign check:
 *   the motors are never driven, the controller runs at a pretend 30 % throttle,
 *   and roll, pitch, yaw rate and the four motor values are printed on the USB
 *   serial port (115200) ten times a second. Tilt the frame by hand and check the
 *   table. Set BENCH_TEST to 0 only when every row is right.
 *
 * LEDs: red = IMU not found (will not arm), blue = disarmed, green = armed,
 *       blue + green (cyan) = bench test.
 */
#include <stdint.h>
#include <math.h>
#include "tm4c123gh6pm.h"
#include "uart.h"
#include "mpu6500.h"
#include "kalman.h"
#include "control.h"
#include "pwm.h"
#include "mav.h"
#include "types.h"
#include "params.h"
#include "watchdog.h"

/* ---- settings ------------------------------------------------------------- */
#define BENCH_TEST        0         /* 1 = props-off sign check, motors never spin  */
#define BENCH_THROTTLE    0.30f     /* pretend throttle in bench test               */
#define ESC_CALIBRATE     0         /* 1 = one-time ESC throttle calibration. PROPS OFF! */

#define MAX_ANGLE_DEG     30.0f     /* full roll / pitch stick = this many degrees  */
#define MAX_YAW_RATE_DPS  120.0f    /* full yaw stick = this many deg/s             */
#define ROLL_STICK_SIGN   ( 1.0f)   /* flip if the stick moves the wrong way        */
#define PITCH_STICK_SIGN  (-1.0f)   /* stick forward (x > 0) = nose down            */
#define YAW_STICK_SIGN    ( 1.0f)

#define RC_TIMEOUT_MS     500u      /* failsafe: no sticks this long -> disarm      */
#define TILT_CUTOFF_DEG   60.0f     /* crash: tilted more than this -> disarm       */

#define WDT_TEST          0         /* 1 = freeze the loop 5 s after boot, to prove the
                                       watchdog resets the Tiva (props OFF). Then back to 0 */

#define RAD2DEG           57.29578f

/* ---- shared with mav.c ---------------------------------------------------- */
volatile uint32_t time_since_boot = 0;   /* ms, counted in SysTick_Handler           */
volatile uint32_t last_rc_ms = 0;        /* set by mav.c on every MANUAL_CONTROL     */
volatile int controllerX, controllerY, controllerZ, controllerR;   /* sticks, from QGC */
volatile int ArmMotors = 0;              /* set by mav.c (arm/disarm command)        */
volatile int ArmAllowed = 0;             /* set here: IMU found and not in bench test */

static volatile uint8_t tick = 0;

/* ---- clock: 80 MHz from the 16 MHz crystal through the PLL ---------------- */
static void PLL_Init80(void)
{
    SYSCTL_RCC2_R |= 0x80000000u;                     /* USERCC2: use RCC2             */
    SYSCTL_RCC2_R |= 0x00000800u;                     /* BYPASS2: run raw while setting */
    if (SYSCTL_RCC_R & 0x00000001u) {                 /* main oscillator off?          */
        SYSCTL_RCC_R &= ~0x00000001u;                 /* MOSCDIS = 0: crystal on       */
        for (volatile uint32_t i = 0; i < 20000u; i++) { }   /* let it start            */
    }
    SYSCTL_RCC_R  = (SYSCTL_RCC_R & ~0x000007C0u) | 0x00000540u;   /* XTAL = 16 MHz    */
    SYSCTL_RCC2_R &= ~0x00000070u;                    /* OSCSRC2 = main oscillator     */
    SYSCTL_RCC2_R &= ~0x00002000u;                    /* PWRDN2 = 0: PLL on            */
    SYSCTL_RCC2_R |= 0x40000000u;                     /* DIV400: 400 MHz PLL output    */
    SYSCTL_RCC2_R  = (SYSCTL_RCC2_R & ~0x1FC00000u) | (4u << 22);  /* 400 / (4+1) = 80 */
    while ((SYSCTL_RIS_R & 0x00000040u) == 0u) { }    /* wait for PLL lock (PLLLRIS)   */
    SYSCTL_RCC2_R &= ~0x00000800u;                    /* BYPASS2 = 0: use the PLL      */
}

/* ---- SysTick: 1 kHz tick -------------------------------------------------- */
static void SysTick_Init1kHz(void)
{
    NVIC_ST_CTRL_R    = 0u;
    NVIC_ST_RELOAD_R  = 80000u - 1u;                  /* 80 MHz / 80000 = 1 kHz        */
    NVIC_ST_CURRENT_R = 0u;
    NVIC_SYS_PRI3_R   = (NVIC_SYS_PRI3_R & 0x00FFFFFFu) | 0x20000000u;  /* priority 1  */
    NVIC_ST_CTRL_R    = 0x07u;                        /* core clock, interrupt, enable */
}

void SysTick_Handler(void)
{
    time_since_boot++;
    tick = 1;
}

/* ---- LEDs on PF1 (red), PF2 (blue), PF3 (green) --------------------------- */
#define LED_RED   0x02u
#define LED_BLUE  0x04u
#define LED_GREEN 0x08u

static void LED_Init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x20u;
    while ((SYSCTL_PRGPIO_R & 0x20u) == 0u) { }
    GPIO_PORTF_DIR_R  |= 0x0Eu;
    GPIO_PORTF_DEN_R  |= 0x0Eu;
    GPIO_PORTF_DATA_R &= ~0x0Eu;
}

static void LED_Set(uint32_t leds)
{
    GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~0x0Eu) | (leds & 0x0Eu);
}

/* ---- bench print: roll, pitch (0.1 deg), yaw rate (deg/s), M1..M4 (0..1000) */
static void bench_print(float roll, float pitch, float gz, const float m[4])
{
    UART0_PrintInt((int32_t)(roll * 10.0f));   UART0_PutByte(',');
    UART0_PrintInt((int32_t)(pitch * 10.0f));  UART0_PutByte(',');
    UART0_PrintInt((int32_t)gz);
    for (int i = 0; i < 4; i++) {
        UART0_PutByte(',');
        UART0_PrintInt((int32_t)(m[i] * 1000.0f));
    }
    UART0_Print("\r\n");
}

#if ESC_CALIBRATE
/* ---- ESC throttle-range calibration (PROPS OFF) ---------------------------
 * 1. Flash with ESC_CALIBRATE 1, USB only, battery disconnected.
 * 2. LED red: all four outputs at 2000 us. Connect the battery.
 *    The ESCs play their tones, then beep to say "maximum stored".
 * 3. Within about 2 s of those beeps, press SW1 (left button).
 *    LED blue: outputs at 1000 us. The ESCs beep to say "minimum stored".
 * 4. Disconnect the battery, set ESC_CALIBRATE back to 0 and reflash.     */
static void esc_calibrate(void)
{
    float full[4] = { MAX_MOTOR_OUT, MAX_MOTOR_OUT, MAX_MOTOR_OUT, MAX_MOTOR_OUT };

    GPIO_PORTF_DIR_R &= ~0x10u;                       /* SW1 = PF4, input with pull-up */
    GPIO_PORTF_PUR_R |=  0x10u;
    GPIO_PORTF_DEN_R |=  0x10u;

    UART0_Print("\r\nESC CALIBRATION - PROPS OFF! Outputs at 2000 us.\r\n"
                "Connect the battery, wait for the ESC beeps, then press SW1.\r\n");
    LED_Set(LED_RED);
    updateMotorsAll(full);                            /* 2000 us */

    while (GPIO_PORTF_DATA_R & 0x10u) { }             /* SW1 reads 0 when pressed */

    writePPMAllOff();                                 /* 1000 us */
    LED_Set(LED_BLUE);
    UART0_Print("Outputs at 1000 us. ESCs should confirm. Set ESC_CALIBRATE 0 and reflash.\r\n");
    while (1) { }
}
#endif

static float clamp_unit(float v) { return v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v); }

int main(void)
{
    uint32_t rst_cause = reset_cause();           /* read before anything else */
    int wdt_reset = (rst_cause & SYSCTL_RESC_WDT0) ? 1 : 0;
    PLL_Init80();                     /* everything below assumes 80 MHz */
    LED_Init();
    UART0_Init();
    initPPM();                        /* ESCs see 1000 us from here on   */
    #if ESC_CALIBRATE
    esc_calibrate();                  /* never returns */
    #endif
    params_init();
    spi0_init();

    uint8_t who = 0;
    int imu_ok = imu_init(&who);

    UART0_Print("\r\nQFC start. WHO_AM_I = ");
    UART0_PrintInt(who);
    UART0_Print(imu_ok ? " (ok)\r\n" : " (IMU NOT FOUND - will not arm)\r\n");
    UART0_Print(params_from_eeprom() ? "Gains: saved values from EEPROM\r\n"
                                     : "Gains: code defaults (nothing saved yet)\r\n");
    
    if (wdt_reset) UART0_Print("WARNING: the last reset was the WATCHDOG (main loop froze)\r\n");

    LED_Set(imu_ok ? LED_BLUE : LED_RED);

    /* Kalman start-up: keep the drone still for about a second */
    kalman_t kf = {0};
    if (imu_ok) {
        UART0_Print("Keep still: measuring gyro bias...\r\n");
        kalman_init(&kf);
    }

    ArmAllowed = imu_ok && !BENCH_TEST;
    UART1_Init();                     /* MAVLink receive interrupt on from here */
    SysTick_Init1kHz();

    if (BENCH_TEST) UART0_Print("BENCH TEST: motors disabled. roll,pitch [0.1 deg], yaw rate [deg/s], M1,M2,M3,M4 [0..1000]\r\n");

    float z[5];
    float m[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float motor_pct[4];
    uint32_t last_ms = time_since_boot;
    int was_armed = 0;
    int32_t disarm_reason = 0;        /* 1 = sticks stopped arriving, 2 = tilt cut-off */
    uint32_t loop_max_counts = 0;     /* worst loop time this second, in 12.5 ns counts */

    watchdog_init(WDT_TIMEOUT_MS);
    while (1) {
        while (!tick) { }             /* wait for the next 1 ms tick */
        tick = 0;
        watchdog_feed();
        uint32_t t_start = NVIC_ST_CURRENT_R;
        uint32_t now = time_since_boot;
        if (WDT_TEST && now > 5000u) { while (1) { } }

        float dt = (float)(now - last_ms) * 0.001f;   /* 1 ms normally, 2 ms after an overrun */
        last_ms = now;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.010f) dt = 0.010f;

        if (!imu_ok) {                /* no IMU: never arm, keep the motors off */
            ArmMotors = 0;
            writePPMAllOff();
            if (now % 1000u == 0u) mavlink_heartbeat_append();
            mavlink_params_service();
            mavlink_pop_queue();
            continue;
        }

        /* 1. state estimate */
        read_z(z);
        Kalman_filter(&kf, z, dt);
        float roll  = kf.mu[0] * RAD2DEG - P.roll_trim;    /* deg, level = 0 after trim, trims calculated during vibration testing */
        float pitch = kf.mu[1] * RAD2DEG - P.pitch_trim;
        float gx = (z[2] - kf.mu[6]) * RAD2DEG;       /* deg/s, gyro minus bias estimate */
        float gy = (z[3] - kf.mu[7]) * RAD2DEG;
        float gz = (z[4] - kf.mu[8]) * RAD2DEG;

        /* 2. safety: failsafe and crash cut-off */
        if (ArmMotors && (int32_t)(now - last_rc_ms) > (int32_t)RC_TIMEOUT_MS) {
            ArmMotors = 0; disarm_reason = 1;                                      /* link lost */
        }
        if (ArmMotors && (fabsf(roll) > TILT_CUTOFF_DEG || fabsf(pitch) > TILT_CUTOFF_DEG)) {
            ArmMotors = 0; disarm_reason = 2;                                      /* tipped over */
        }
        if (!ArmAllowed) ArmMotors = 0;

        /* 3. setpoints from the sticks (MANUAL_CONTROL: x, y, r = -1000..1000, z = 0..1000) */
        float thr      = (float)controllerZ * 0.001f;
        if (thr < 0.0f) thr = 0.0f;
        if (thr > 1.0f) thr = 1.0f;
        float roll_sp  = ROLL_STICK_SIGN  * clamp_unit(controllerY * 0.001f) * MAX_ANGLE_DEG;
        float pitch_sp = PITCH_STICK_SIGN * clamp_unit(controllerX * 0.001f) * MAX_ANGLE_DEG;
        float yaw_sp   = YAW_STICK_SIGN   * clamp_unit(controllerR * 0.001f) * MAX_YAW_RATE_DPS;

        /* 4. control and motors */
        if (BENCH_TEST) {
            control_update(dt, BENCH_THROTTLE, 0.0f, 0.0f, 0.0f, roll, pitch, gx, gy, gz, m);
            writePPMAllOff();                         /* never drive the motors */
            LED_Set(LED_BLUE | LED_GREEN);
            if (now % 100u == 0u) bench_print(roll, pitch, gz, m);
        } else if (ArmMotors) {
            if (!was_armed) { control_reset(); disarm_reason = 0; }   /* fresh integrators on every arm */
            control_update(dt, thr, roll_sp, pitch_sp, yaw_sp, roll, pitch, gx, gy, gz, m);
            for (int i = 0; i < 4; i++) motor_pct[i] = m[i] * 100.0f;
            updateMotorsAll(motor_pct);
            LED_Set(LED_GREEN);
        } else {
            control_reset();
            writePPMAllOff();
            LED_Set(LED_BLUE);
        }
        was_armed = ArmMotors;

        /* 5. telemetry: queue a few messages, send at most one per loop */
        if (now % 20u == 0u) {                        /* 50 Hz */
            angle_t  a = { roll / RAD2DEG, pitch / RAD2DEG, kf.mu[2] };       /* rad, trimmed */
            sensor_t s = { 0.0f, 0.0f, 0.0f, gx / RAD2DEG, gy / RAD2DEG, gz / RAD2DEG };  /* rad/s */
            mavlink_attitude_send(&a, &s);
            mavlink_motors_append(m, ArmMotors && !BENCH_TEST);   /* what each ESC is told */
        }
        if (now % 1000u == 0u) {                      /* 1 Hz */
            mavlink_heartbeat_append();
            mavlink_named_int_append("LOOP_US", (int32_t)(loop_max_counts / 80u));
            if (wdt_reset) mavlink_named_int_append("WDT_RESET", 1);
            mavlink_named_int_append("RESET", (int32_t)rst_cause);   /* why it last started */
            if (disarm_reason) mavlink_named_int_append("DISARM", disarm_reason);   /* why the motors were cut */
            loop_max_counts = 0;
        }
        mavlink_params_service();
        mavlink_pop_queue();

        /* loop time: whole ticks passed x 80000 + what SysTick counted down since the start */
        uint32_t ticks, t_end;
        do { ticks = time_since_boot; t_end = NVIC_ST_CURRENT_R; } while (ticks != time_since_boot);
        int32_t used = (int32_t)(ticks - now) * 80000 + (int32_t)t_start - (int32_t)t_end;
        if (used > (int32_t)loop_max_counts) loop_max_counts = (uint32_t)used;
    }
}