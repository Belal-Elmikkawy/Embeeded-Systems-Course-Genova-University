/*
 * File:   pwm.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "pwm.h"


// Latest motor command percentages (-100..100), module-internal.
static volatile int16_t left_pwm  = 0;
static volatile int16_t right_pwm = 0;


/// Init OC1..OC4 as edge-aligned 10 kHz PWM and map them to RD1..RD4.
void OCx_PWM_Init(void) {
    TRISDbits.TRISD1 = 0;
    TRISDbits.TRISD2 = 0;
    TRISDbits.TRISD3 = 0;
    TRISDbits.TRISD4 = 0;

    OC1CON1bits.OCTSEL = 0b111; OC1CON1bits.OCM = 0b110;
    OC1R = 0; OC1RS = PTPER_VALUE;

    OC2CON1bits.OCTSEL = 0b111; OC2CON1bits.OCM = 0b110;
    OC2R = 0; OC2RS = PTPER_VALUE;

    OC3CON1bits.OCTSEL = 0b111; OC3CON1bits.OCM = 0b110;
    OC3R = 0; OC3RS = PTPER_VALUE;

    OC4CON1bits.OCTSEL = 0b111; OC4CON1bits.OCM = 0b110;
    OC4R = 0; OC4RS = PTPER_VALUE;

    // Each OC resets at its own OCxRS
    OC1CON2bits.SYNCSEL = 0x1F;
    OC2CON2bits.SYNCSEL = 0x1F;
    OC3CON2bits.SYNCSEL = 0x1F;
    OC4CON2bits.SYNCSEL = 0x1F;

    RPOR0bits.RP65R = 16; // RD1 - OC1 (left  backward)
    RPOR1bits.RP66R = 17; // RD2 - OC2 (left  forward)
    RPOR1bits.RP67R = 18; // RD3 - OC3 (right backward)
    RPOR2bits.RP68R = 19; // RD4 - OC4 (right forward)
}


/// Differential drive: left = speed - yaw, right = speed + yaw (saturated).
void move_motors(int speed_percentage, int yaw_rate_percentage)
{
    int32_t l = (int32_t)speed_percentage - (int32_t)yaw_rate_percentage;
    int32_t r = (int32_t)speed_percentage + (int32_t)yaw_rate_percentage;

    if (l >  100) l =  100;
    if (l < -100) l = -100;
    if (r >  100) r =  100;
    if (r < -100) r = -100;

    left_pwm  = (int16_t)l;
    right_pwm = (int16_t)r;
}


/// Map the signed duty percentages onto the four OCxR registers.
void setMotorPWM(void)
{
    // Left: + -> RD2 (OC2), - -> RD1 (OC1)
    if (left_pwm >= 0) {
        OC1R = 0;
        OC2R = (uint16_t)((int32_t)PTPER_VALUE * left_pwm / 100);
    } else {
        OC2R = 0;
        OC1R = (uint16_t)((int32_t)PTPER_VALUE * (-left_pwm) / 100);
    }

    // Right: + -> RD4 (OC4), - -> RD3 (OC3)
    if (right_pwm >= 0) {
        OC3R = 0;
        OC4R = (uint16_t)((int32_t)PTPER_VALUE * right_pwm / 100);
    } else {
        OC4R = 0;
        OC3R = (uint16_t)((int32_t)PTPER_VALUE * (-right_pwm) / 100);
    }
}


/// Re-enable PWM output.
void Start_PWM(void) {
    OC1CON1bits.OCM = 0b110;
    OC2CON1bits.OCM = 0b110;
    OC3CON1bits.OCM = 0b110;
    OC4CON1bits.OCM = 0b110;
}

/// Set all duty cycles to 0 (motors stopped, modules still running).
void Pause_PWM(void)
{
    OC1R = 0;
    OC2R = 0;
    OC3R = 0;
    OC4R = 0;
    left_pwm  = 0;
    right_pwm = 0;
}

/// Disable the OC modules entirely.
void Stop_PWM(void) {
    OC1CON1bits.OCM = 0b000;
    OC2CON1bits.OCM = 0b000;
    OC3CON1bits.OCM = 0b000;
    OC4CON1bits.OCM = 0b000;

    OC1R = 0;
    OC2R = 0;
    OC3R = 0;
    OC4R = 0;
}
