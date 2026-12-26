/* 12 V DC gearmotor, 30:1, 11 PPR hall encoder. */
#pragma once
#include <stdint.h>
#define COUNTS_PER_REV 1320            /* 11 PPR * 4 edges * 30, at the output shaft */
#define SUPPLY_V       12.0f
void    motor_init(void);
void    motor_set_voltage(float volts);   /* sign = direction */
int16_t motor_encoder_count(void);        /* free running, wraps */
#ifdef SIM
void    motor_sim_step(float dt);
void    motor_sim_load(float torque_nm);
#endif
