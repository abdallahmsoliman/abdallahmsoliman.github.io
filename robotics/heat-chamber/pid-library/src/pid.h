/* pid.h - small fixed-rate PID controller, plain C99 so it also builds for AVR/STM32.
 *
 * - derivative acts on the measurement (no kick when the setpoint steps)
 * - first-order low-pass on the derivative
 * - anti-windup by back-calculation from the saturated output
 */
#ifndef PID_H
#define PID_H
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp, ki, kd;       /* parallel form gains */
    float dt;               /* sample time [s] */
    float tau_d;            /* derivative filter time constant [s] */
    float kaw;              /* anti-windup gain [1/s], 0 disables it */
    float out_min, out_max; /* actuator limits */
} pid_config_t;

typedef struct {
    pid_config_t cfg;
    float integral;
    float d_state;
    float prev_meas;
    int   first_run;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *p, const pid_config_t *cfg);
void  pid_reset(pid_ctrl_t *p);
/* ff is added before saturation, so anti-windup also accounts for it */
float pid_update(pid_ctrl_t *p, float setpoint, float meas, float ff);

#ifdef __cplusplus
}
#endif
#endif
