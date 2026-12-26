#include "pid.h"

void pid_init(pid_ctrl_t *p, const pid_config_t *cfg)
{
    p->cfg = *cfg;
    pid_reset(p);
}

void pid_reset(pid_ctrl_t *p)
{
    p->integral = 0.0f;
    p->d_state = 0.0f;
    p->prev_meas = 0.0f;
    p->first_run = 1;
}

float pid_update(pid_ctrl_t *p, float setpoint, float meas, float ff)
{
    const pid_config_t *c = &p->cfg;
    const float err = setpoint - meas;

    if (p->first_run) {             /* otherwise the first derivative is garbage */
        p->prev_meas = meas;
        p->first_run = 0;
    }

    /* backward Euler low-pass of -d(meas)/dt */
    const float raw_d = -(meas - p->prev_meas) / c->dt;
    p->d_state += (c->dt / (c->tau_d + c->dt)) * (raw_d - p->d_state);
    p->prev_meas = meas;

    const float u = c->kp * err + p->integral + c->kd * p->d_state + ff;
    float u_sat = u;
    if (u_sat > c->out_max) u_sat = c->out_max;
    if (u_sat < c->out_min) u_sat = c->out_min;

    p->integral += c->dt * (c->ki * err + c->kaw * (u_sat - u));
    return u_sat;
}
