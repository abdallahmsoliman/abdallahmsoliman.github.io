/* Read sequence: START, addr+W, reg, repeated START, addr+R, then DMA moves the data.
 * The CPU is only needed for the four short events before the data phase. */
#include "i2c1_dma.h"
#include "board.h"

#define TIMEOUT_CYC (SYSCLK_HZ / 200u)      /* 5 ms */
#define ERR_FLAGS   (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)

static volatile enum { IDLE, ADDR_W, SEND_REG, ADDR_R, DATA } state;
static uint8_t dev, regn;
static void (*done_cb)(int);

static void peripheral_setup(void)
{
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = 42;                         /* APB1 = 42 MHz */
    I2C1->CCR = I2C_CCR_FS | 35;            /* fast mode, 42 MHz / (3 * 35) = 400 kHz */
    I2C1->TRISE = 13;                       /* 300 ns * 42 MHz + 1 */
    I2C1->CR1 = I2C_CR1_PE;
}

void i2c1_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    /* A slave reset mid-byte can hold SDA low: clock it out by hand first */
    GPIOB->OTYPER |= (1u << 8) | (1u << 9);
    GPIOB->ODR |= (1u << 8) | (1u << 9);
    gpio_mode(GPIOB, 9, 0);
    gpio_mode(GPIOB, 8, 1);
    for (int i = 0; i < 9 && !(GPIOB->IDR & (1u << 9)); ++i) {
        GPIOB->BSRR = 1u << (8 + 16); delay_ms(1);
        GPIOB->BSRR = 1u << 8;        delay_ms(1);
    }
    gpio_af(GPIOB, 8, 4);
    gpio_af(GPIOB, 9, 4);
    peripheral_setup();

    /* DMA1 stream 0 channel 1 = I2C1_RX */
    DMA1_Stream0->PAR = (uint32_t)&I2C1->DR;
    NVIC_SetPriority(I2C1_EV_IRQn, 6);
    NVIC_SetPriority(I2C1_ER_IRQn, 6);
    NVIC_SetPriority(DMA1_Stream0_IRQn, 6);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
    NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

int i2c1_busy(void) { return state != IDLE; }

static void finish(int status)
{
    I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITERREN | I2C_CR2_DMAEN | I2C_CR2_LAST);
    I2C1->CR1 |= I2C_CR1_STOP;
    state = IDLE;
    if (done_cb) done_cb(status);
}

int i2c1_read_dma(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len, void (*done)(int))
{
    if (state != IDLE || len < 2) return -1;
    const uint32_t t0 = cycles_now();
    while (I2C1->CR1 & I2C_CR1_STOP)        /* previous STOP still on the wire */
        if (cycles_now() - t0 > TIMEOUT_CYC) return -1;
    dev = addr; regn = reg; done_cb = done;

    DMA1_Stream0->CR = 0;
    while (DMA1_Stream0->CR & DMA_SxCR_EN) {}
    DMA1->LIFCR = 0x3Du;                    /* all stream 0 flags */
    DMA1_Stream0->M0AR = (uint32_t)buf;
    DMA1_Stream0->NDTR = len;
    DMA1_Stream0->CR = (1u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_EN;

    state = ADDR_W;
    I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_START;
    return 0;
}

void I2C1_EV_IRQHandler(void)
{
    const uint32_t sr1 = I2C1->SR1;
    if (sr1 & I2C_SR1_SB) {
        I2C1->DR = (uint8_t)(dev << 1 | (state == ADDR_R));
    } else if (sr1 & I2C_SR1_ADDR) {
        if (state == ADDR_W) {
            (void)I2C1->SR2;                /* SR1 then SR2 read clears ADDR */
            I2C1->DR = regn;
            state = SEND_REG;
        } else {
            /* LAST makes the peripheral NACK the final DMA byte */
            I2C1->CR2 = (I2C1->CR2 & ~I2C_CR2_ITEVTEN) | I2C_CR2_DMAEN | I2C_CR2_LAST;
            state = DATA;
            (void)I2C1->SR2;
        }
    } else if ((sr1 & I2C_SR1_BTF) && state == SEND_REG) {
        state = ADDR_R;
        I2C1->CR1 |= I2C_CR1_START;
    }
}

void I2C1_ER_IRQHandler(void)
{
    I2C1->SR1 = (uint16_t)~ERR_FLAGS;       /* rc_w0 bits */
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    finish(-1);
}

void DMA1_Stream0_IRQHandler(void)
{
    DMA1->LIFCR = 0x3Du;
    finish(0);
}

static volatile int sync_status;
static void sync_done(int s) { sync_status = s; }

int i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    /* DMA + LAST cannot NACK a single byte in time, so read two and drop one */
    uint8_t two[2];
    uint8_t *dst = len == 1 ? two : buf;
    sync_status = 1;
    if (i2c1_read_dma(addr, reg, dst, len == 1 ? 2 : len, sync_done)) return -1;
    const uint32_t t0 = cycles_now();
    while (sync_status == 1)
        if (cycles_now() - t0 > TIMEOUT_CYC) {
            NVIC_DisableIRQ(I2C1_EV_IRQn);
            DMA1_Stream0->CR &= ~DMA_SxCR_EN;
            peripheral_setup();
            state = IDLE;
            NVIC_EnableIRQ(I2C1_EV_IRQn);
            return -1;
        }
    if (len == 1) buf[0] = two[0];
    return sync_status;
}

static int wait_flag(uint32_t flag)
{
    const uint32_t t0 = cycles_now();
    while (!(I2C1->SR1 & flag)) {
        if ((I2C1->SR1 & I2C_SR1_AF) || cycles_now() - t0 > TIMEOUT_CYC) {
            I2C1->SR1 = (uint16_t)~ERR_FLAGS;
            I2C1->CR1 |= I2C_CR1_STOP;
            return -1;
        }
    }
    return 0;
}

int i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (state != IDLE) return -1;
    const uint32_t t0 = cycles_now();
    while (I2C1->CR1 & I2C_CR1_STOP)
        if (cycles_now() - t0 > TIMEOUT_CYC) return -1;
    I2C1->CR1 |= I2C_CR1_START;
    if (wait_flag(I2C_SR1_SB)) return -1;
    I2C1->DR = (uint8_t)(addr << 1);
    if (wait_flag(I2C_SR1_ADDR)) return -1;
    (void)I2C1->SR2;
    I2C1->DR = reg;
    if (wait_flag(I2C_SR1_TXE)) return -1;
    I2C1->DR = val;
    if (wait_flag(I2C_SR1_BTF)) return -1;
    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;
}
