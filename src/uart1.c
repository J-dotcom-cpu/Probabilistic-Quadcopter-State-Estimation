/*
 * uart1.c - UART1 to the ESP32 (MAVLink), register level
 *   PC4 = U1RX  <- ESP32 IO33 (TX)
 *   PC5 = U1TX  -> ESP32 IO32 (RX)
 *   2 Mbaud, 8N1, FIFOs on, RX + RX-timeout interrupt (IRQ 6 -> UART1_ISR in mav.c)
 */
#include <stdint.h>
#include "tm4c123gh6pm.h"
#include "uart.h"

void UART1_Init(void)
{
    SYSCTL_RCGCUART_R |= 0x02u;                       /* power UART1  */
    SYSCTL_RCGCGPIO_R |= 0x04u;                       /* power port C */
    while ((SYSCTL_PRUART_R & 0x02u) == 0u) { }
    while ((SYSCTL_PRGPIO_R & 0x04u) == 0u) { }

    /* PC4, PC5 only. Never touch PC0-PC3: they are the JTAG/SWD pins you flash through. */
    GPIO_PORTC_AFSEL_R |= 0x30u;
    GPIO_PORTC_PCTL_R   = (GPIO_PORTC_PCTL_R & ~0x00FF0000u) | 0x00220000u;   /* 2 = U1RX/U1TX */
    GPIO_PORTC_DEN_R   |= 0x30u;
    GPIO_PORTC_AMSEL_R &= ~0x30u;

    UART1_CTL_R  = 0u;                                /* off while configuring */
    /* 16 MHz clock, HSE (divide by 8): 16e6 / (8 x 2e6) = 1.0 -> IBRD 1, FBRD 0
       At 80 MHz instead: keep HSE and use IBRD 5, FBRD 0.                      */
    UART1_IBRD_R = 1u;
    UART1_FBRD_R = 0u;
    UART1_LCRH_R = 0x70u;                             /* 8 bits, no parity, 1 stop, FIFOs on */
    UART1_CC_R   = 0u;                                /* system clock */

    UART1_IFLS_R = (UART1_IFLS_R & ~0x38u) | 0x10u;   /* RX interrupt when FIFO is 1/2 full */
    UART1_ICR_R  = 0x7FFu;                            /* clear anything pending             */
    UART1_IM_R   = 0x50u;                             /* RXIM + RTIM: the timeout interrupt
                                                         fires for the last few bytes of a
                                                         message that never fill the FIFO   */

    NVIC_PRI1_R = (NVIC_PRI1_R & ~0x00E00000u) | 0x00400000u;   /* IRQ 6 priority 2 */
    NVIC_EN0_R  = 1u << 6;                                       /* enable IRQ 6     */

    UART1_CTL_R = 0x321u;                             /* UARTEN | HSE | TXE | RXE */
}

/* Blocking send: waits while the TX FIFO is full. */
void UART1_PutByte(uint8_t b)
{
    while ((UART1_FR_R & 0x20u) != 0u) { }            /* TXFF */
    UART1_DR_R = b;
}

/* Non-blocking read: 0 and the byte if one is waiting, -1 if the RX FIFO is empty. */
int UART1_ReadByte(uint8_t *b)
{
    if ((UART1_FR_R & 0x10u) != 0u) return -1;        /* RXFE */
    *b = (uint8_t)(UART1_DR_R & 0xFFu);
    return 0;
}

/* Clear the RX and RX-timeout interrupt flags (end of UART1_ISR). */
void UART1_RX_Clear(void)
{
    UART1_ICR_R = 0x50u;
}
