#include "board.h"

void board_clock_init(void)
{
#ifndef SIM                              /* QEMU has no PLL model to wait for */
    FLASH->ACR = FLASH_ACR_LATENCY_2WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV2;
    /* 16 MHz / 16 * 336 / 4 = 84 MHz; Q = 7 gives 48 MHz; R must be >= 2 */
    RCC->PLLCFGR = 16u | (336u << RCC_PLLCFGR_PLLN_Pos) | (1u << RCC_PLLCFGR_PLLP_Pos)
                 | (7u << RCC_PLLCFGR_PLLQ_Pos) | (2u << RCC_PLLCFGR_PLLR_Pos);
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
#endif
}

void gpio_mode(GPIO_TypeDef *p, unsigned pin, unsigned mode)
{
    p->MODER = (p->MODER & ~(3u << (2 * pin))) | (mode << (2 * pin));
}

void gpio_af(GPIO_TypeDef *p, unsigned pin, unsigned af)
{
    const unsigned s = 4 * (pin & 7u);
    p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(0xFu << s)) | (af << s);
    gpio_mode(p, pin, 2);
}

void uart2_init(uint32_t baud)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    gpio_af(GPIOA, 2, 7);
    gpio_af(GPIOA, 3, 7);
    USART2->BRR = (SYSCLK_HZ / 2 + baud / 2) / baud;   /* APB1 clock */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart2_puts(const char *s)
{
    while (*s) {
        while (!(USART2->SR & USART_SR_TXE)) {}
        USART2->DR = (uint8_t)*s++;
    }
}

void cycles_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_ms(uint32_t ms)
{
    while (ms--) {
        const uint32_t t0 = cycles_now();
        while (cycles_now() - t0 < SYSCLK_HZ / 1000u) {}
    }
}
