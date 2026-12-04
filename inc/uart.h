#ifndef __UART_H__
#define __UART_H__
#include "stdint.h"
#include "tm4c123gh6pm.h"

void UART0_Init(void);
void UART0_PutByte(char c);
void UART0_Print(const char *s);

/* UART1 <-> ESP32 (MAVLink), in uart1.c */
void UART1_Init(void);
void UART1_PutByte(uint8_t b);
int  UART1_ReadByte(uint8_t *b);     /* 0 = got a byte, -1 = FIFO empty */
void UART1_RX_Clear(void);

#endif
