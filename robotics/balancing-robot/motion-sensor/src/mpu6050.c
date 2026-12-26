#include "mpu6050.h"

enum { REG_SMPLRT_DIV = 0x19, REG_CONFIG = 0x1A, REG_GYRO_CONFIG = 0x1B, REG_ACCEL_CONFIG = 0x1C,
       REG_INT_PIN_CFG = 0x37, REG_INT_ENABLE = 0x38, REG_PWR_MGMT_1 = 0x6B, REG_WHO_AM_I = 0x75 };

#define G0         9.80665f
#define DEG2RAD    0.01745329252f
#define MOVE_LIMIT 0.05f          /* rad/s peak-to-peak allowed during calibration */

static mpu_status_t write_checked(mpu6050_t *m, uint8_t reg, uint8_t val)
{
    uint8_t rb;
    if (m->bus.write_reg(m->bus.ctx, reg, val)) return MPU_ERR_BUS;
    if (m->bus.read_regs(m->bus.ctx, reg, &rb, 1)) return MPU_ERR_BUS;
    return rb == val ? MPU_OK : MPU_ERR_VERIFY;
}

mpu_status_t mpu6050_init(mpu6050_t *m, const mpu_bus_t *bus, const mpu_config_t *cfg)
{
    static const float gyro_lsb[] = {131.0f, 65.5f, 32.8f, 16.4f};   /* LSB per deg/s */
    uint8_t id = 0;
    m->bus = *bus;
    m->gyro_scale = DEG2RAD / gyro_lsb[cfg->gyro_fs];
    m->acc_scale = G0 / (float)(16384 >> cfg->acc_fs);
    m->gyro_bias[0] = m->gyro_bias[1] = m->gyro_bias[2] = 0.0f;

    if (bus->write_reg(bus->ctx, REG_PWR_MGMT_1, 0x80)) return MPU_ERR_BUS;   /* reset */
    bus->delay_ms(100);
    if (bus->read_regs(bus->ctx, REG_WHO_AM_I, &id, 1)) return MPU_ERR_BUS;
    if (id != 0x68) return MPU_ERR_ID;                      /* many clones answer 0x70 or 0x98 */

    /* With the DLPF on, the gyro output rate is 1 kHz */
    const uint16_t rate = cfg->rate_hz < 4 ? 4 : (cfg->rate_hz > 1000 ? 1000 : cfg->rate_hz);
    const uint8_t seq[][2] = {
        {REG_PWR_MGMT_1, 0x01},                             /* wake up, clock from X gyro PLL */
        {REG_SMPLRT_DIV, (uint8_t)(1000 / rate - 1)},
        {REG_CONFIG, cfg->dlpf},
        {REG_GYRO_CONFIG, (uint8_t)(cfg->gyro_fs << 3)},
        {REG_ACCEL_CONFIG, (uint8_t)(cfg->acc_fs << 3)},
        {REG_INT_PIN_CFG, 0x10},                            /* 50 us pulse, cleared by any read */
        {REG_INT_ENABLE, 0x01},                             /* data ready */
    };
    for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; ++i) {
        const mpu_status_t s = write_checked(m, seq[i][0], seq[i][1]);
        if (s != MPU_OK) return s;
    }
    bus->delay_ms(30);                                      /* gyro start-up */
    return MPU_OK;
}

static float be16(const uint8_t *p) { return (float)(int16_t)((uint16_t)p[0] << 8 | p[1]); }

void mpu6050_decode(const mpu6050_t *m, const uint8_t raw[MPU_BURST_LEN], mpu_sample_t *out)
{
    for (int i = 0; i < 3; ++i) {
        out->acc[i] = be16(raw + 2 * i) * m->acc_scale;
        out->gyro[i] = be16(raw + 8 + 2 * i) * m->gyro_scale - m->gyro_bias[i];
    }
    out->temp = be16(raw + 6) / 340.0f + 36.53f;
}

mpu_status_t mpu6050_read(mpu6050_t *m, mpu_sample_t *out)
{
    uint8_t raw[MPU_BURST_LEN];
    if (m->bus.read_regs(m->bus.ctx, MPU_BURST_REG, raw, MPU_BURST_LEN)) return MPU_ERR_BUS;
    mpu6050_decode(m, raw, out);
    return MPU_OK;
}

mpu_status_t mpu6050_calibrate_gyro(mpu6050_t *m, uint16_t n, uint32_t period_ms)
{
    float sum[3] = {0}, lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    mpu_sample_t s;
    if (n == 0) return MPU_ERR_VERIFY;
    m->gyro_bias[0] = m->gyro_bias[1] = m->gyro_bias[2] = 0.0f;
    for (uint16_t k = 0; k < n; ++k) {
        const mpu_status_t st = mpu6050_read(m, &s);
        if (st != MPU_OK) return st;
        for (int i = 0; i < 3; ++i) {
            sum[i] += s.gyro[i];
            if (s.gyro[i] < lo[i]) lo[i] = s.gyro[i];
            if (s.gyro[i] > hi[i]) hi[i] = s.gyro[i];
        }
        m->bus.delay_ms(period_ms);
    }
    for (int i = 0; i < 3; ++i) if (hi[i] - lo[i] > MOVE_LIMIT) return MPU_ERR_MOVING;
    for (int i = 0; i < 3; ++i) m->gyro_bias[i] = sum[i] / n;
    return MPU_OK;
}
