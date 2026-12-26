/* Estimator and controller of the balancing robot. No hardware access, so sim/ runs the same file on a PC. */
#pragma once
#include <stdint.h>

typedef struct {                 /* Kalman filter: pitch angle and gyro bias */
    float angle, bias;
    float P[2][2];
} kalman_t;

typedef struct {
    kalman_t kf;
    int   armed, settled;
    float wheel, wheel_rate;     /* wheel angle relative to the body [rad], filtered rate */
    float pos_ref, vel_ref;
    float pos, vel, rate;
} balance_t;

void  kalman_init(kalman_t *k, float angle0);
float kalman_step(kalman_t *k, float gyro, float acc_angle, float acc_norm, float dt);

void  balance_init(balance_t *b);
/* acc along forward/up body axes [m/s^2], gyro pitch rate [rad/s], dcount = encoder counts since last call
 * (mean of both wheels), v_cmd [m/s]. Returns the motor voltage, 0 while disarmed. */
float balance_step(balance_t *b, float acc_fwd, float acc_up, float gyro, float dcount, float v_cmd);
