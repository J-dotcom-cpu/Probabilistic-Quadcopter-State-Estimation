#include <stdint.h>
#include "tm4c123gh6pm.h"

extern uint32_t _etext, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

void Reset_Handler(void)
{
    uint32_t *src = &_etext, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;            // copy initialised data to RAM
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0;    // zero uninitialised data

    *(volatile uint32_t *)0xE000ED88 |= (0xFu << 20); // enable the FPU (CPACR)
    __asm volatile ("dsb\n isb");

    main();
    while (1) { }
}

void Default_Handler(void)
{
    if (SYSCTL_PRPWM_R & 0x01u)   /* PWM0 powered? */
        PWM0_ENABLE_R = 0;        /* stop all four motor signals */
    while (1) { }
}
void NMI_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UART1_ISR(void)         __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector")))
void (* const vector_table[])(void) = {
    (void (*)(void))&_estack,  // initial stack pointer
    Reset_Handler,             //  1 reset
    NMI_Handler,               //  2
    HardFault_Handler,         //  3
    Default_Handler,           //  4 MemManage
    Default_Handler,           //  5 BusFault
    Default_Handler,           //  6 UsageFault
    0, 0, 0, 0,                //  7-10 reserved
    Default_Handler,           // 11 SVCall
    Default_Handler,           // 12 Debug monitor
    0,                         // 13 reserved
    Default_Handler,           // 14 PendSV
    SysTick_Handler,           // 15 SysTick
    /* chip interrupts: IRQ n is entry 16 + n */
    Default_Handler,           // IRQ 0  GPIO port A
    Default_Handler,           // IRQ 1  GPIO port B
    Default_Handler,           // IRQ 2  GPIO port C
    Default_Handler,           // IRQ 3  GPIO port D  (IMU INT on PD2)
    Default_Handler,           // IRQ 4  GPIO port E
    Default_Handler,           // IRQ 5  UART0
    UART1_ISR,                 // IRQ 6  UART1        (MAVLink from the ESP32)
};