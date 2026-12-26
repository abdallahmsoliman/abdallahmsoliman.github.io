/* TIM1_CH1 PA8: 20 kHz PWM. PB4/PB5: H-bridge direction. TIM3 PA6/PA7: quadrature encoder. */
#include "motor_hw.h"
#include "board.h"
#define PWM_TOP 4200u                    /* 84 MHz / 4200 = 20 kHz */

void motor_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    gpio_mode(GPIOB, 4, 1);
    gpio_mode(GPIOB, 5, 1);
    gpio_af(GPIOA, 8, 1);
    TIM1->ARR = PWM_TOP - 1;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    gpio_af(GPIOA, 6, 2);
    gpio_af(GPIOA, 7, 2);
    GPIOA->PUPDR |= (1u << 12) | (1u << 14);
    TIM3->SMCR = 3;                      /* encoder mode 3: count both edges of both channels */
    TIM3->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (3u << TIM_CCMR1_IC1F_Pos) | (3u << TIM_CCMR1_IC2F_Pos);
    TIM3->ARR = 0xFFFF;
    TIM3->CR1 = TIM_CR1_CEN;
}

void motor_set_voltage(float v)
{
    float mag = v < 0 ? -v : v;
    if (mag > SUPPLY_V) mag = SUPPLY_V;
    GPIOB->BSRR = v >= 0 ? (1u << 4) | (1u << (5 + 16)) : (1u << 5) | (1u << (4 + 16));
    TIM1->CCR1 = (uint32_t)(mag / SUPPLY_V * PWM_TOP);
}

int16_t motor_encoder_count(void) { return (int16_t)TIM3->CNT; }
