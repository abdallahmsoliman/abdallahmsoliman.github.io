/* Replaces motor_hw.c in the QEMU build. Same motor values as ../motor-model. */
#include "motor_hw.h"
#include <math.h>
static const float R = 2.9f, KE = 0.33f, KT = 0.30f, J = 0.0018f, B = 0.002f, TC = 0.03f;
static float volts, w, pos, load;

void motor_init(void) {}
void motor_set_voltage(float v) { volts = fminf(fmaxf(v, -SUPPLY_V), SUPPLY_V); }
void motor_sim_load(float t) { load = t; }
int16_t motor_encoder_count(void)
{
    return (int16_t)(int32_t)floorf(pos * (COUNTS_PER_REV / 6.2831853f));
}
void motor_sim_step(float dt)
{
    const float i = (volts - KE * w) / R;    /* L/R is about 1 ms, neglected */
    w += dt / J * (KT * i - B * w - (TC + load) * tanhf(w / 0.3f));
    pos += dt * w;
}
