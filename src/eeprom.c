/*
 * eeprom.c - the TM4C123's built-in EEPROM, register level.
 * Sequence from the TM4C123GH6PM datasheet, "EEPROM Initialization and Configuration".
 */
#include "tm4c123gh6pm.h"
#include "eeprom.h"

#define EEDONE_WORKING  0x01u      /* EEDONE: an operation is still running            */
#define EESUPP_ERRORS   0x0Cu      /* EESUPP: PRETRY | ERETRY, a previous write failed */

static void wait_done(void)
{
    while (EEPROM_EEDONE_R & EEDONE_WORKING) { }
}

int eeprom_init(void)
{
    SYSCTL_RCGCEEPROM_R |= 0x01u;                     /* power the EEPROM module       */
    while ((SYSCTL_PREEPROM_R & 0x01u) == 0u) { }
    for (volatile int i = 0; i < 10; i++) { }         /* at least 6 cycles             */
    wait_done();
    if (EEPROM_EESUPP_R & EESUPP_ERRORS) return -1;

    SYSCTL_SREEPROM_R |=  0x01u;                      /* reset the module once         */
    for (volatile int i = 0; i < 10; i++) { }
    SYSCTL_SREEPROM_R &= ~0x01u;
    while ((SYSCTL_PREEPROM_R & 0x01u) == 0u) { }
    for (volatile int i = 0; i < 10; i++) { }
    wait_done();
    if (EEPROM_EESUPP_R & EESUPP_ERRORS) return -1;
    return 0;
}

uint32_t eeprom_read(uint32_t block, uint32_t word)
{
    EEPROM_EEBLOCK_R  = block;
    EEPROM_EEOFFSET_R = word;
    return EEPROM_EERDWR_R;
}

int eeprom_write(uint32_t block, uint32_t word, uint32_t value)
{
    if (eeprom_read(block, word) == value) return 0;  /* unchanged: save the wear */
    EEPROM_EEBLOCK_R  = block;
    EEPROM_EEOFFSET_R = word;
    EEPROM_EERDWR_R   = value;
    wait_done();
    return (eeprom_read(block, word) == value) ? 0 : -1;
}