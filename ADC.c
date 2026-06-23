/*
 * File:   ADC.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "xc.h"
#include "ADC.h"
#include <math.h>

/// Configure ADC1 timing and sampling/conversion mode.
void setupADC(int is_auto_sample, int is_auto_convert)
{
    AD1CON3bits.ADCS = 8; // 1 TAD = 8 TCYs

    AD1CON1bits.ASAM = 0; // manual sampling
    if(is_auto_sample){
        AD1CON1bits.ASAM = 1; // auto sampling
    }

    AD1CON1bits.SSRC = 0; // manual conversion
    if(is_auto_convert)
    {
        AD1CON1bits.SSRC = 7; // auto conversion
        AD1CON3bits.SAMC = 8; // sampling time = 8 TADs
    }

    AD1CON2bits.CHPS = 0; // channel 0

    AD1CON1bits.ADON = 1; // ADC on
}

/// Enable channel scan mode.
void setScanSeqMode()
{
    AD1CON2bits.CSCNA = 1;
}

/// Enable analog pins and the IR sensor (RA3 high).
void setAnalogPins()
{
    ANSELBbits.ANSB11 = 1; // AN11
    ANSELBbits.ANSB15 = 1; // AN15
    TRISAbits.TRISA3 = 0;
    LATAbits.LATA3 = 1;
}

/// Scan AN11 and AN15.
void setScanPorts()
{
    AD1CON2bits.SMPI = 2-1; // inputs scanned before DONE
    AD1CSSLbits.CSS11 = 1;
    AD1CSSLbits.CSS15 = 1;
}

/// IR distance in cm (4th-order fit on the sensor voltage).
float readIRDist()
{
    float IR_reading = ADC1BUF1;
    IR_reading = (IR_reading*3.3/1023.0);
    IR_reading = 2.34 - 4.74*IR_reading + 4.06*pow(IR_reading,2) - 1.60*pow(IR_reading,3) + 0.24*pow(IR_reading,4);
    return IR_reading * 100.0f;
}

/// Battery voltage in V (x3 partition factor).
double readVBat()
{
    double vbattery = ADC1BUF0;
    vbattery = 3.0*(vbattery*3.3/1023.0);
    return vbattery;
}
