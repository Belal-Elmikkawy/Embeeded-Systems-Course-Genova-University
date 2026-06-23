/*
 * File:   timer.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef TIMER_H
#define TIMER_H

#include <xc.h>

#define TIMER1 1
#define TIMER2 2

// TCKPS value for the 1:256 prescaler, and its ratio.
#define TIMER_PRESCALER_256   3
#define TIMER_PRESCALER_VALUE 256

// Fosc in Hz, used to derive the period register.
#define TIMER_CLOCK_FREQ_HZ   144000000

#define MS_COUNT_NUM  (TIMER_CLOCK_FREQ_HZ / 2 / TIMER_PRESCALER_VALUE) / 1000.0

#define CALCULATE_COUNT_VAL(ms)  ((uint16_t)((ms) * MS_COUNT_NUM))

extern volatile uint8_t  timer1_expired;
extern volatile uint8_t  timer2_expired;
extern volatile uint8_t  timer1_expirey_counter;
extern volatile uint16_t timer2_counter;

/// Configure and start a timer with the given period (ms).
void tmr_setup_period(int timer, int ms);

/// Wait until the current period elapses (1 if it had already expired).
int tmr_wait_period(int timer);

/// Block for about 'ms' milliseconds on the given timer.
void tmr_wait_ms(int timer, int ms);

#endif // TIMER_H
