/* Board support for the Nucleo-F446RE: 84 MHz clock, USART2 console, cycle counter. */
#pragma once
#include "stm32f4xx.h"
#include <stdint.h>

#define SYSCLK_HZ 84000000u

void     board_clock_init(void);     /* HSI -> PLL -> 84 MHz, APB1 42 MHz, APB2 84 MHz */
void     uart2_init(uint32_t baud);  /* PA2 TX, PA3 RX (ST-LINK virtual COM port) */
void     uart2_puts(const char *s);
void     cycles_init(void);
static inline uint32_t cycles_now(void) { return DWT->CYCCNT; }
void     delay_ms(uint32_t ms);      /* busy wait on the cycle counter */
/* mode: 0 in, 1 out, 2 alternate, 3 analog */
void     gpio_mode(GPIO_TypeDef *p, unsigned pin, unsigned mode);
void     gpio_af(GPIO_TypeDef *p, unsigned pin, unsigned af);
