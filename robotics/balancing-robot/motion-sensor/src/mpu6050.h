/* MPU-6050 driver written from the register map (InvenSense RM-MPU-6000A).
 * Hardware access goes through mpu_bus_t, so the logic can be tested on a PC. */
#pragma once
#include <stdint.h>

typedef struct {
    int  (*write_reg)(void *ctx, uint8_t reg, uint8_t val);                 /* 0 = ok */
    int  (*read_regs)(void *ctx, uint8_t reg, uint8_t *buf, uint8_t len);   /* 0 = ok */
    void (*delay_ms)(uint32_t ms);
    void *ctx;
} mpu_bus_t;

typedef enum { MPU_OK = 0, MPU_ERR_BUS = -1, MPU_ERR_ID = -2, MPU_ERR_VERIFY = -3, MPU_ERR_MOVING = -4 } mpu_status_t;
typedef enum { MPU_GYRO_250, MPU_GYRO_500, MPU_GYRO_1000, MPU_GYRO_2000 } mpu_gyro_fs_t;
typedef enum { MPU_ACC_2G, MPU_ACC_4G, MPU_ACC_8G, MPU_ACC_16G } mpu_acc_fs_t;

typedef struct {
    mpu_gyro_fs_t gyro_fs;
    mpu_acc_fs_t  acc_fs;
    uint8_t       dlpf;        /* 1..6 -> 184,94,44,21,10,5 Hz bandwidth */
    uint16_t      rate_hz;     /* 4..1000 */
} mpu_config_t;

typedef struct { float acc[3]; float gyro[3]; float temp; } mpu_sample_t;  /* m/s^2, rad/s, degC */

typedef struct {
    mpu_bus_t bus;
    float acc_scale, gyro_scale;
    float gyro_bias[3];
} mpu6050_t;

#define MPU_BURST_REG 0x3B     /* ACCEL_XOUT_H, 14 bytes: accel, temp, gyro */
#define MPU_BURST_LEN 14

mpu_status_t mpu6050_init(mpu6050_t *m, const mpu_bus_t *bus, const mpu_config_t *cfg);
void         mpu6050_decode(const mpu6050_t *m, const uint8_t raw[MPU_BURST_LEN], mpu_sample_t *out);
mpu_status_t mpu6050_read(mpu6050_t *m, mpu_sample_t *out);
/* Average n samples at rest. Rejects the result if the sensor moved. */
mpu_status_t mpu6050_calibrate_gyro(mpu6050_t *m, uint16_t n, uint32_t period_ms);
