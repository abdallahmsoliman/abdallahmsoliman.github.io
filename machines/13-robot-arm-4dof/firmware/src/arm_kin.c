#include "arm_kin.h"
#include <math.h>
#define PI_F 3.14159265f
#define DEG  (PI_F / 180.0f)

const float arm_qmin[4] = {-90 * DEG, 0 * DEG, -150 * DEG, -110 * DEG};
const float arm_qmax[4] = { 90 * DEG, 160 * DEG, 0 * DEG,    80 * DEG};

void arm_fk(const float q[4], pose_t *p)
{
    const float a = q[1], b = a + q[2], c = b + q[3];
    const float rad = ARM_L1 * cosf(a) + ARM_L2 * cosf(b) + ARM_L3 * cosf(c);
    p->x = rad * cosf(q[0]);
    p->y = rad * sinf(q[0]);
    p->z = ARM_D1 + ARM_L1 * sinf(a) + ARM_L2 * sinf(b) + ARM_L3 * sinf(c);
    p->pitch = c;
}

ik_status_t arm_ik(const pose_t *p, float q[4])
{
    const float rad = sqrtf(p->x * p->x + p->y * p->y);
    const float wr = rad - ARM_L3 * cosf(p->pitch);         /* wrist position in the arm plane */
    const float wz = p->z - ARM_D1 - ARM_L3 * sinf(p->pitch);
    const float d2 = wr * wr + wz * wz;
    float c2 = (d2 - ARM_L1 * ARM_L1 - ARM_L2 * ARM_L2) / (2 * ARM_L1 * ARM_L2);
    if (c2 > 1.0f && c2 < 1.0f + 1e-5f) c2 = 1.0f;          /* rounding at full stretch */
    if (c2 > 1.0f || c2 < -1.0f) return IK_UNREACHABLE;

    q[0] = rad > 1e-3f ? atan2f(p->y, p->x) : 0.0f;
    q[2] = -acosf(c2);                                      /* elbow up */
    q[1] = atan2f(wz, wr) - atan2f(ARM_L2 * sinf(q[2]), ARM_L1 + ARM_L2 * cosf(q[2]));
    q[3] = p->pitch - q[1] - q[2];
    for (int i = 0; i < 4; ++i)
        if (q[i] < arm_qmin[i] - 1e-4f || q[i] > arm_qmax[i] + 1e-4f) return IK_LIMIT;
    return IK_OK;
}

void traj_plan(traj_t *t, const float a[4], const float b[4], float vmax, float amax)
{
    /* quintic peaks: 1.875 dq/T and 5.7735 dq/T^2. All joints share the slowest joint's time. */
    t->T = 0.05f;
    for (int i = 0; i < 4; ++i) {
        t->q0[i] = a[i];
        t->dq[i] = b[i] - a[i];
        const float d = fabsf(t->dq[i]);
        t->T = fmaxf(t->T, fmaxf(1.875f * d / vmax, sqrtf(5.7735f * d / amax)));
    }
}

int traj_eval(const traj_t *t, float time, float q[4])
{
    const float s = fminf(fmaxf(time / t->T, 0.0f), 1.0f);
    const float k = s * s * s * (10.0f + s * (-15.0f + 6.0f * s));
    for (int i = 0; i < 4; ++i) q[i] = t->q0[i] + k * t->dq[i];
    return time >= t->T;
}
