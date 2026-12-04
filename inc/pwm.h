#ifndef __PWM_H__
#define __PWM_H__
#include "stdint.h"
#include "tm4c123gh6pm.h"

/*
 * ESC outputs, PWM module 0 (servo-style pulses, 1000-2000 us)
 *   M1 front-left  = PB6 = M0PWM0 (generator 0, A)
 *   M2 front-right = PB7 = M0PWM1 (generator 0, B)
 *   M3 back-left   = PB4 = M0PWM2 (generator 1, A)
 *   M4 back-right  = PB5 = M0PWM3 (generator 1, B)
 * LaunchPad note: PB6/PB7 are tied to PD0/PD1 by R9/R10 on the LaunchPad,
 * so never use PD0/PD1 as outputs.
 */

/* Internal motor values are in the range [0:100] */
#define MIN_MOTOR_OUT (0.0f)
#define MAX_MOTOR_OUT (100.0f)

#define PPM_MIN 1000   /* us, motor stopped. Must match the ESC calibration */
#define PPM_MAX 2000   /* us, full throttle                                 */

#define PWM_FREQ_HZ 400  /* 400 Hz suits multirotor ESCs (SimonK/BLHeli).
                            If your ESCs misbehave, try 50.                  */

int  initPPM(void);                 /* needs the 80 MHz clock; outputs start at PPM_MIN */
void writePPMAllOff(void);          /* all four to PPM_MIN */
void updateMotorsAll(float *values);/* values[0..3] = M1..M4, 0..100 */

float mapf(float x, float in_min, float in_max, float out_min, float out_max);

#endif