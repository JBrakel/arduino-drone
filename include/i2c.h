#ifndef I2C_H
#define I2C_H

#include <avr/io.h>
#include <stdio.h>
#include "config.h"

void i2c_init(void);
uint8_t i2c_start(void);
uint8_t i2c_write(uint8_t data);
void i2c_stop(void);
uint8_t i2c_read_ack(void);
uint8_t i2c_read_nack(void);
uint8_t i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
uint8_t i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *value);
uint8_t i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);

#endif