/*
 * eeprom.h - the TM4C123's built-in 2 KB EEPROM (32 blocks x 16 words), register level
 */
#ifndef EEPROM_H
#define EEPROM_H


#include <stdint.h>

int      eeprom_init(void);                                 /* 0 = ok, -1 = EEPROM error   */
uint32_t eeprom_read(uint32_t block, uint32_t word);        /* word 0..15                  */
int      eeprom_write(uint32_t block, uint32_t word, uint32_t value);   /* 0 = ok; blocks
                                                               for a few ms: never while armed */
#endif /* EEPROM_H */