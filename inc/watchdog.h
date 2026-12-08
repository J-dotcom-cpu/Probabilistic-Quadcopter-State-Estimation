/*
 * watchdog.h - Watchdog Timer 0: resets the Tiva if the main loop stops.
 *
 * The main loop calls watchdog_feed() every 1 ms. If it ever stops (code stuck
 * in a loop, a fault handler, an interrupt that never ends), nobody feeds the
 * watchdog and it resets the whole chip after WDT_TIMEOUT_MS. During the reset
 * the motor pins float and the 10k pull-downs (R13-R16) hold them low, so the
 * ESCs see no pulses and stop the motors. After the reboot the drone is disarmed.
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>

#define WDT_TIMEOUT_MS  100u      /* no feed for this long = reset */

uint32_t reset_cause(void);       /* why the LAST reset happened, then cleared:
                                     1 = reset pin, 2 = power-on, 4 = brown-out
                                     (supply dipped), 8 = watchdog, 16 = software;
                                     bits add up. Call once, first thing in main(). */
void watchdog_init(uint32_t timeout_ms);  /* starts it; it can't be stopped again */
void watchdog_feed(void);         /* "still alive": call every loop             */

#endif /* WATCHDOG_H */