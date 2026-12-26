// Thin C++ wrapper around pid.c
#pragma once
#include "pid.h"

class Pid {
public:
    explicit Pid(const pid_config_t &cfg) { pid_init(&p_, &cfg); }
    float update(float setpoint, float meas, float ff = 0.0f) { return pid_update(&p_, setpoint, meas, ff); }
    void  reset() { pid_reset(&p_); }
    float integral() const { return p_.integral; }
private:
    pid_ctrl_t p_;
};
