/* MPU-6050 INT pin (PB0) -> EXTI0 -> DMA burst read -> decode in main -> CSV on USART2. */
#include "board.h"
#include "i2c1_dma.h"
#include "mpu6050.h"
#include <stdio.h>

#define MPU_ADDR 0x68

static uint8_t raw[MPU_BURST_LEN];
static volatile uint32_t ready, dropped, bus_errors;

static int wr(void *c, uint8_t r, uint8_t v) { (void)c; return i2c1_write_reg(MPU_ADDR, r, v); }
static int rd(void *c, uint8_t r, uint8_t *b, uint8_t n) { (void)c; return i2c1_read_regs(MPU_ADDR, r, b, n); }

static void burst_done(int status) { if (status) ++bus_errors; else ready = 1; }

void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI_PR_PR0;
    if (ready || i2c1_read_dma(MPU_ADDR, MPU_BURST_REG, raw, MPU_BURST_LEN, burst_done)) ++dropped;
}

static void drdy_irq_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    gpio_mode(GPIOB, 0, 0);
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI0) | SYSCFG_EXTICR1_EXTI0_PB;
    EXTI->RTSR |= EXTI_RTSR_TR0;
    EXTI->IMR |= EXTI_IMR_MR0;
    NVIC_SetPriority(EXTI0_IRQn, 7);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

int main(void)
{
    char line[96];
    mpu6050_t imu;
    const mpu_bus_t bus = {wr, rd, delay_ms, 0};
    const mpu_config_t cfg = {MPU_GYRO_500, MPU_ACC_4G, 3, 200};

    board_clock_init();
    cycles_init();
    uart2_init(115200);
    i2c1_init();

    mpu_status_t st;
    while ((st = mpu6050_init(&imu, &bus, &cfg)) != MPU_OK) {
        snprintf(line, sizeof line, "imu init failed (%d)\r\n", (int)st);
        uart2_puts(line);
        delay_ms(500);
    }
    while (mpu6050_calibrate_gyro(&imu, 400, 5) != MPU_OK) uart2_puts("keep the board still\r\n");

    uart2_puts("ax_mm_s2,ay_mm_s2,az_mm_s2,gx_mrad_s,gy_mrad_s,gz_mrad_s,dropped,errors\r\n");
    drdy_irq_init();
    for (uint32_t n = 0;;) {
        if (!ready) { __WFI(); continue; }
        mpu_sample_t s;
        mpu6050_decode(&imu, raw, &s);
        ready = 0;
        if (++n % 10 == 0) {                /* 20 lines per second */
            snprintf(line, sizeof line, "%d,%d,%d,%d,%d,%d,%u,%u\r\n",
                     (int)(s.acc[0] * 1000), (int)(s.acc[1] * 1000), (int)(s.acc[2] * 1000),
                     (int)(s.gyro[0] * 1000), (int)(s.gyro[1] * 1000), (int)(s.gyro[2] * 1000),
                     (unsigned)dropped, (unsigned)bus_errors);
            uart2_puts(line);
        }
    }
}
