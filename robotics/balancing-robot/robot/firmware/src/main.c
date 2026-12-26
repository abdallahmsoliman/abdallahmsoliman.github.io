/* Two-wheeled balancing robot, Nucleo-F446RE.
 * IMU data-ready interrupt (200 Hz) -> DMA read -> Kalman + LQR in the main loop -> PWM.
 *
 * PB8/PB9 I2C1 to MPU-6050, PB0 its INT pin
 * left motor:  PWM PA8 (TIM1_CH1), dir PB4/PB5,   encoder PA6/PA7 (TIM3)
 * right motor: PWM PA9 (TIM1_CH2), dir PB12/PB13, encoder PB6/PB7 (TIM4)
 * PA0: battery through 10k / 3k3 | PA2/PA3: UART, "v<mm/s>\n" sets the speed
 */
#include "balance.h"
#include "board.h"
#include "i2c1_dma.h"
#include "mpu6050.h"
#include <stdio.h>
#include <stdlib.h>

#define MPU_ADDR 0x68
#define PWM_TOP  4200u
#define BATT_MIN 9.9f                       /* 3S LiPo */

static uint8_t raw[MPU_BURST_LEN];
static volatile uint32_t ready, dropped;

static int wr(void *c, uint8_t r, uint8_t v) { (void)c; return i2c1_write_reg(MPU_ADDR, r, v); }
static int rd(void *c, uint8_t r, uint8_t *b, uint8_t n) { (void)c; return i2c1_read_regs(MPU_ADDR, r, b, n); }
static void burst_done(int st) { if (st) ++dropped; else ready = 1; }

void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI_PR_PR0;
    if (i2c1_read_dma(MPU_ADDR, MPU_BURST_REG, raw, MPU_BURST_LEN, burst_done)) ++dropped;
}

static void encoder_init(TIM_TypeDef *t)
{
    t->SMCR = 3;
    t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (3u << TIM_CCMR1_IC1F_Pos) | (3u << TIM_CCMR1_IC2F_Pos);
    t->ARR = 0xFFFF;
    t->CR1 = TIM_CR1_CEN;
}

static void hw_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    gpio_mode(GPIOB, 4, 1); gpio_mode(GPIOB, 5, 1); gpio_mode(GPIOB, 12, 1); gpio_mode(GPIOB, 13, 1);
    gpio_af(GPIOA, 8, 1); gpio_af(GPIOA, 9, 1);
    TIM1->ARR = PWM_TOP - 1;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    gpio_af(GPIOA, 6, 2); gpio_af(GPIOA, 7, 2); gpio_af(GPIOB, 6, 2); gpio_af(GPIOB, 7, 2);
    encoder_init(TIM3); encoder_init(TIM4);
    gpio_mode(GPIOA, 0, 3);
    ADC->CCR = 1u << ADC_CCR_ADCPRE_Pos;    /* 84 / 4 = 21 MHz */
    ADC1->SMPR2 = 7;
    ADC1->CR2 = ADC_CR2_ADON;
}

static void drdy_irq_on(void)
{
    gpio_mode(GPIOB, 0, 0);
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI0) | SYSCFG_EXTICR1_EXTI0_PB;
    EXTI->RTSR |= EXTI_RTSR_TR0;
    EXTI->IMR |= EXTI_IMR_MR0;
    NVIC_SetPriority(EXTI0_IRQn, 7);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

static float battery_volts(void)
{
    ADC1->SR = 0;
    ADC1->SQR3 = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC)) {}
    return (float)ADC1->DR * (3.3f / 4095.0f) * (13.3f / 3.3f);
}

static uint32_t duty(float v, float batt)
{
    float d = (v < 0 ? -v : v) / batt;
    return (uint32_t)((d > 1 ? 1 : d) * PWM_TOP);
}

static void drive(float v, float batt)      /* scaled by battery voltage so the gains stay valid */
{
    const int fwd = v >= 0;
    GPIOB->BSRR = fwd ? (1u << 4) | (1u << 21) : (1u << 5) | (1u << 20);
    GPIOB->BSRR = fwd ? (1u << 13) | (1u << 28) : (1u << 12) | (1u << 29);   /* mirrored motor */
    TIM1->CCR1 = TIM1->CCR2 = duty(v, batt);
}

static float poll_speed_command(float v_cmd)
{
    static char buf[10];
    static unsigned n;
    if (!(USART2->SR & (USART_SR_RXNE | USART_SR_ORE))) return v_cmd;
    const char c = (char)USART2->DR;
    if (c != '\n' && c != '\r') { if (n < sizeof buf - 1) buf[n++] = c; return v_cmd; }
    buf[n] = 0;
    if (n > 1 && buf[0] == 'v') {
        const long mm = strtol(buf + 1, 0, 10);
        if (mm >= -500 && mm <= 500) v_cmd = (float)mm * 1e-3f;
    }
    n = 0;
    return v_cmd;
}

int main(void)
{
    char line[80];
    mpu6050_t imu;
    balance_t bal;
    const mpu_bus_t bus = {wr, rd, delay_ms, 0};
    const mpu_config_t cfg = {MPU_GYRO_500, MPU_ACC_4G, 2, 200};

    board_clock_init(); cycles_init(); uart2_init(115200); hw_init(); drive(0, 12); i2c1_init();
    while (mpu6050_init(&imu, &bus, &cfg) != MPU_OK) { uart2_puts("imu not found\r\n"); delay_ms(500); }
    while (mpu6050_calibrate_gyro(&imu, 300, 5) != MPU_OK) uart2_puts("lay the robot still\r\n");
    balance_init(&bal);
    int16_t el = (int16_t)TIM3->CNT, er = (int16_t)TIM4->CNT;
    float v_cmd = 0, batt = battery_volts();
    uint32_t worst = 0, last = cycles_now();
    drdy_irq_on();

    for (uint32_t n = 0;;) {
        v_cmd = poll_speed_command(v_cmd);
        if (!ready) {
            /* no IMU data for 20 ms: stop the motors */
            if (cycles_now() - last > SYSCLK_HZ / 50u) { drive(0, 12); bal.armed = 0; bal.settled = 0; }
            continue;
        }
        ready = 0;
        const uint32_t t0 = last = cycles_now();
        mpu_sample_t s;
        mpu6050_decode(&imu, raw, &s);
        const int16_t l = (int16_t)TIM3->CNT, r = (int16_t)TIM4->CNT;
        const int16_t dl = (int16_t)((uint16_t)l - (uint16_t)el), dr = (int16_t)((uint16_t)r - (uint16_t)er);
        el = l; er = r;
        /* IMU mounted with X forward, Z up, Y along the axle. Right motor is mirrored. */
        const float u = balance_step(&bal, s.acc[0], s.acc[2], s.gyro[1], 0.5f * (float)(dl - dr), v_cmd);
        batt += 0.01f * (battery_volts() - batt);
        drive(batt > BATT_MIN ? u : 0, batt);
        const uint32_t dur = cycles_now() - t0;
        if (dur > worst) worst = dur;

        if (++n % 20 == 0) {                /* 10 Hz, short enough for the 5 ms budget at 115200 baud */
            snprintf(line, sizeof line, "%d,%d,%d,%u,%u\r\n", (int)(bal.kf.angle * 1000), (int)(bal.pos * 1000),
                     (int)(u * 1000), (unsigned)(worst / 84u), (unsigned)dropped);
            uart2_puts(line);
        }
    }
}
