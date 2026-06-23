/*
 * File:   pwm.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef PWM_H
#define PWM_H

#include <xc.h>
#include <stdint.h>

#define FCY 72000000UL      // instruction cycle frequency
#define PWM_FREQ 10000      // 10 kHz PWM
#define PTPER_VALUE ((FCY / PWM_FREQ) - 1)

/// Init OC1..OC4 as 10 kHz PWM on RD1..RD4.
void OCx_PWM_Init(void);

/// Re-arm / disable the OC modules.
void Start_PWM(void);
void Pause_PWM(void);
void Stop_PWM(void);

/// Compute left/right duty from speed and yaw rate (saturated to +/-100%).
void move_motors(int speed_percentage, int yaw_rate_percentage);

/// Load the current left/right duty onto the OCxR registers.
void setMotorPWM(void);

#endif
