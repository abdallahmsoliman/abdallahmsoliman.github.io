/* PC test: a fake register file stands in for the sensor. */
#include "mpu6050.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c) do { if (!(c)) { printf("  FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

typedef struct { uint8_t r[128]; int fail; int stuck; int shake; unsigned waited, reads; } fake_t;
static fake_t f;

static int wr(void *c, uint8_t reg, uint8_t v)
{
    fake_t *d = c;
    if (d->fail) return -1;
    if (reg == 0x6B && (v & 0x80)) { memset(d->r, 0, sizeof d->r); d->r[0x6B] = 0x40; d->r[0x75] = 0x68; return 0; }
    if (reg != d->stuck) d->r[reg] = v;
    return 0;
}
static void put(uint8_t reg, int16_t v) { f.r[reg] = (uint8_t)((uint16_t)v >> 8); f.r[reg + 1] = (uint8_t)v; }
static int rd(void *c, uint8_t reg, uint8_t *b, uint8_t n)
{
    fake_t *d = c;
    if (d->fail) return -1;
    if (d->shake && reg == MPU_BURST_REG) put(0x43, (int16_t)(++d->reads % 2 ? 2000 : -2000));
    memcpy(b, d->r + reg, n);
    return 0;
}
static void wait(uint32_t ms) { f.waited += ms; }
static int near(float a, float b, float tol) { return fabsf(a - b) < tol; }

int main(void)
{
    const mpu_bus_t bus = {wr, rd, wait, &f};
    const mpu_config_t cfg = {MPU_GYRO_500, MPU_ACC_4G, 3, 200};
    mpu6050_t m; mpu_sample_t s;

    memset(&f, 0, sizeof f);
    CHECK(mpu6050_init(&m, &bus, &cfg) == MPU_OK);
    CHECK(f.r[0x6B] == 0x01 && f.r[0x19] == 4 && f.r[0x1A] == 3 && f.r[0x1B] == 0x08 && f.r[0x1C] == 0x08);
    CHECK(f.waited >= 100);                             /* reset time respected */

    put(0x3B, 0); put(0x3D, -8192); put(0x3F, 8192);    /* 0, -1 g, +1 g at 4 g range */
    put(0x41, -3400);                                   /* 26.53 degC */
    put(0x43, 655); put(0x45, -655); put(0x47, 0);      /* +-10 deg/s at 500 range */
    CHECK(mpu6050_read(&m, &s) == MPU_OK);
    CHECK(near(s.acc[1], -9.80665f, 1e-3f) && near(s.acc[2], 9.80665f, 1e-3f));
    CHECK(near(s.temp, 26.53f, 1e-2f));
    CHECK(near(s.gyro[0], 0.174533f, 1e-4f) && near(s.gyro[1], -0.174533f, 1e-4f));

    CHECK(mpu6050_calibrate_gyro(&m, 50, 5) == MPU_OK); /* constant offset must vanish */
    CHECK(mpu6050_read(&m, &s) == MPU_OK && near(s.gyro[0], 0, 1e-5f));

    f.shake = 1; CHECK(mpu6050_calibrate_gyro(&m, 50, 5) == MPU_ERR_MOVING); f.shake = 0;
    f.stuck = 0x1B; CHECK(mpu6050_init(&m, &bus, &cfg) == MPU_ERR_VERIFY); f.stuck = 0;
    f.fail = 1; CHECK(mpu6050_init(&m, &bus, &cfg) == MPU_ERR_BUS);
    puts(failures ? "TESTS FAILED" : "all MPU-6050 driver tests passed");
    return failures != 0;
}
