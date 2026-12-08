/*
 * watchdog.c - Watchdog Timer 0, register level (TM4C123GH6PM datasheet, ch. 11).
 *
 * WDT0 counts down from LOAD at the 80 MHz system clock. The first time it
 * reaches 0 it raises its interrupt flag and starts again; if it reaches 0 a
 * second time with the flag still set, it resets the chip (RESEN). Feeding =
 * writing ICR, which clears the flag and reloads the counter. So LOAD is half
 * the timeout. The interrupt itself is never enabled in the NVIC, so no
 * handler runs; only the reset matters.
 */
#include "tm4c123gh6pm.h"
#include "watchdog.h"

#define SYSCLK_HZ  80000000u

static int running = 0;

int watchdog_caused_reset(void)
{
    uint32_t cause = SYSCTL_RESC_R;
    SYSCTL_RESC_R = 0;                                /* clear, ready for next time */
    return (cause & SYSCTL_RESC_WDT0) ? 1 : 0;
}

void watchdog_init(uint32_t timeout_ms)
{
    SYSCTL_RCGCWD_R |= SYSCTL_RCGCWD_R0;              /* clock WDT0                 */
    while ((SYSCTL_PRWD_R & SYSCTL_PRWD_R0) == 0u) { }

    WATCHDOG0_LOAD_R = (SYSCLK_HZ / 1000u) * timeout_ms / 2u;   /* two rounds = timeout */
    WATCHDOG0_TEST_R |= WDT_TEST_STALL;               /* pause while a debugger halts */
    WATCHDOG0_CTL_R  |= WDT_CTL_RESEN | WDT_CTL_INTEN;   /* INTEN starts it, for good */
    running = 1;
}

void watchdog_feed(void)
{
    if (running) WATCHDOG0_ICR_R = 1u;                /* any value: clear and reload */
}