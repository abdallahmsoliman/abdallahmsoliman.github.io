#include "balance.h"
#include "gains.h"
#include <math.h>

#define COUNTS_PER_REV 1320.0f
#define V_MAX     11.0f
#define TILT_ARM  0.07f          /* arm when held within 4 deg of upright ... */
#define ARM_TICKS 100            /* ... for 0.5 s */
#define TILT_OFF  0.70f          /* 40 deg: it has fallen, cut the motors */
#define ACC_LIMIT 1.5f           /* m/s^2 */
#define V_FRICTION 0.28f         /* volts that just overcome Coulomb friction */
#define G0 9.80665f

void kalman_init(kalman_t *k, float a0)
{
    k->angle = a0; k->bias = 0;
    k->P[0][0] = 0.1f; k->P[0][1] = k->P[1][0] = 0; k->P[1][1] = 0.01f;
}

float kalman_step(kalman_t *k, float gyro, float acc_angle, float acc_norm, float dt)
{
    const float q_angle = 2e-5f, q_bias = 1e-7f;           /* per step at 200 Hz */
    /* The accelerometer only shows tilt when the robot is not accelerating: trust it less otherwise */
    const float dev = fabsf(acc_norm - G0) / G0;
    const float r = 0.5f * (1.0f + 200.0f * dev * dev);

    k->angle += dt * (gyro - k->bias);
    k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0]) + q_angle;
    k->P[0][1] -= dt * k->P[1][1];
    k->P[1][0] -= dt * k->P[1][1];
    k->P[1][1] += q_bias;

    const float s = k->P[0][0] + r, k0 = k->P[0][0] / s, k1 = k->P[1][0] / s;
    const float e = acc_angle - k->angle;
    k->angle += k0 * e;
    k->bias += k1 * e;
    const float p00 = k->P[0][0], p01 = k->P[0][1];
    k->P[0][0] -= k0 * p00; k->P[0][1] -= k0 * p01;
    k->P[1][0] -= k1 * p00; k->P[1][1] -= k1 * p01;
    return k->angle;
}

void balance_init(balance_t *b)
{
    kalman_init(&b->kf, 0);
    b->armed = 0; b->settled = -1;                          /* -1: filter not initialised yet */
    b->wheel = b->wheel_rate = b->pos_ref = b->vel_ref = b->pos = b->vel = b->rate = 0;
}

float balance_step(balance_t *b, float acc_fwd, float acc_up, float gyro, float dcount, float v_cmd)
{
    /* pitch > 0 = leaning forward; at rest acc_fwd = -g sin(pitch), acc_up = g cos(pitch) */
    const float acc_angle = atan2f(-acc_fwd, acc_up);
    if (b->settled < 0) { kalman_init(&b->kf, acc_angle); b->settled = 0; }
    const float pitch = kalman_step(&b->kf, gyro, acc_angle, sqrtf(acc_fwd * acc_fwd + acc_up * acc_up), CTRL_DT);
    b->rate = gyro - b->kf.bias;

    const float dphi = dcount * (6.2831853f / COUNTS_PER_REV);
    b->wheel += dphi;
    b->wheel_rate += 0.35f * (dphi / CTRL_DT - b->wheel_rate);

    /* The encoder measures wheel minus body angle, so add the pitch back */
    b->pos = WHEEL_R * (b->wheel + pitch);
    b->vel = WHEEL_R * (b->wheel_rate + b->rate);

    if (b->armed && fabsf(pitch) > TILT_OFF) { b->armed = 0; b->settled = 0; }
    if (!b->armed) {
        b->settled = fabsf(pitch) < TILT_ARM ? b->settled + 1 : 0;
        if (b->settled < ARM_TICKS) return 0;
        b->armed = 1;
        b->wheel = -pitch; b->pos = 0; b->pos_ref = 0; b->vel_ref = 0;
    }

    const float dv = ACC_LIMIT * CTRL_DT;
    b->vel_ref += fmaxf(-dv, fminf(dv, v_cmd - b->vel_ref));
    b->pos_ref += b->vel_ref * CTRL_DT;
    float e = b->pos - b->pos_ref;
    if (e > 0.25f)  { e = 0.25f;  b->pos_ref = b->pos - e; }    /* after a hard push do not race back */
    if (e < -0.25f) { e = -0.25f; b->pos_ref = b->pos - e; }

    float u = -(K_POS * e + K_VEL * (b->vel - b->vel_ref) + K_PITCH * pitch + K_RATE * b->rate);
    u += V_FRICTION * tanhf(u / 0.3f);
    return fmaxf(-V_MAX, fminf(V_MAX, u));
}
