/* I2C1 on PB8 (SCL) / PB9 (SDA), 400 kHz. Reads run on interrupts + DMA, writes block. */
#pragma once
#include <stdint.h>

void i2c1_init(void);
int  i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t val);                  /* blocking */
int  i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);    /* blocking wrapper */
/* Non-blocking, len >= 2. done(0) or done(-1) is called from interrupt context. */
int  i2c1_read_dma(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len, void (*done)(int status));
int  i2c1_busy(void);
