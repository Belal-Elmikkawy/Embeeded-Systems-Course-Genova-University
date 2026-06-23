/*
 * File:   ADC.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef ADC_HEADER
#define	ADC_HEADER
#include <xc.h>

/// Configure ADC1 (auto sample / auto convert selectable).
void setupADC(int is_auto_sample, int is_auto_convert);

/// Enable channel scan mode.
void setScanSeqMode();

/// Enable the analog pins (AN11, AN15) and the IR sensor.
void setAnalogPins();

/// Select the channels to scan (AN11, AN15).
void setScanPorts();

/// IR distance in cm.
float readIRDist();

/// Battery voltage in V.
double readVBat();

#endif	/* ADC_HEADER */
