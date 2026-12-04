/*
 * uart0.c - UART0 on the LaunchPad's USB serial port (PA0 = RX, PA1 = TX)
 * 115200 baud, 8N1, at the 80 MHz system clock.
 */
#include "uart.h"

void UART0_Init(void)
{
    SYSCTL_RCGCUART_R |= 0x01u;                       /* power UART0  */
    SYSCTL_RCGCGPIO_R |= 0x01u;                       /* power port A */
    while ((SYSCTL_PRUART_R & 0x01u) == 0u) { }
    while ((SYSCTL_PRGPIO_R & 0x01u) == 0u) { }

    GPIO_PORTA_AFSEL_R |= 0x03u;
    GPIO_PORTA_PCTL_R   = (GPIO_PORTA_PCTL_R & 0xFFFFFF00u) | 0x00000011u;
    GPIO_PORTA_AMSEL_R &= ~0x03u;
    GPIO_PORTA_DEN_R   |= 0x03u;

    UART0_CTL_R  = 0u;
    UART0_IBRD_R = 43u;                               /* 80e6 / (16 x 115200) = 43.403 */
    UART0_FBRD_R = 26u;                               /* round(0.403 x 64)             */
    UART0_LCRH_R = 0x70u;                             /* 8N1, FIFOs on                 */
    UART0_CC_R   = 0u;
    UART0_CTL_R  = 0x301u;                            /* UARTEN | TXE | RXE            */
}

void UART0_PutByte(char c)
{
    while ((UART0_FR_R & 0x20u) != 0u) { }            /* wait while TX FIFO full */
    UART0_DR_R = (uint8_t)c;
}

void UART0_Print(const char *s)
{
    while (*s) UART0_PutByte(*s++);
}

void UART0_PrintInt(int32_t v)
{
    char d[11];
    int n = 0;
    uint32_t x;
    if (v < 0) { UART0_PutByte('-'); x = (uint32_t)(-(v + 1)) + 1u; } else x = (uint32_t)v;
    do { d[n++] = (char)('0' + (x % 10u)); x /= 10u; } while (x != 0u);
    while (n > 0) UART0_PutByte(d[--n]);
}