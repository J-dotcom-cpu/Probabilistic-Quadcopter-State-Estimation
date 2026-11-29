/*
 * i2c.h - I2C0 master driver interface for the TM4C123GH6PM (register level)
 *
 * Pins:  PB2 = I2C0SCL,  PB3 = I2C0SDA  (alternate function 3)
 *
 * You implement these functions in src/i2c.c using the datasheet chapters
 * "System Control" (RCGCI2C, RCGCGPIO), "GPIO" (AFSEL, ODR, DEN, PCTL)
 * and "Inter-Integrated Circuit (I2C) Interface" (MCR, MTPR, MSA, MDR, MCS).
 *
 * Bus speed: MTPR = (SysClk / (20 * SCL_Hz)) - 1
 *            e.g. 16 MHz clock, 400 kHz bus -> MTPR = 1
 *                 80 MHz clock, 400 kHz bus -> MTPR = 9
 *
 * All functions return true on success, false if the device did not
 * acknowledge (wrong address, bad wiring, missing pull-ups) or an error bit
 * was set in I2C0_MCS.
 */
#ifndef I2C_H
#define I2C_H

#include <stdint.h>
#include <stdbool.h>

/* Enable clocks, configure PB2/PB3 for I2C0 and set the bus speed. */
void i2c0_init(uint32_t sys_clk_hz, uint32_t bus_hz);

/* Write one byte to a register: START, addr+W, reg, value, STOP. */
bool i2c0_write_reg(uint8_t addr7, uint8_t reg, uint8_t value);

/* Read one register: START, addr+W, reg, repeated START, addr+R, data, STOP. */
bool i2c0_read_reg(uint8_t addr7, uint8_t reg, uint8_t *value);

/* Read 'len' consecutive registers starting at 'start_reg' into 'buf'
 * (burst read - the device auto-increments the register address).
 * Used for the 14-byte accel/temp/gyro read starting at 0x3B. */
bool i2c0_read_regs(uint8_t addr7, uint8_t start_reg, uint8_t *buf, uint8_t len);

#endif /* I2C_H */