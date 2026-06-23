/*
 * File:   timer.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "xc.h"
#include "timer.h"
#include "stdint.h"
#include <math.h>

volatile uint8_t timer1_expirey_counter = 0;

// Base period (ms) of each timer, used by tmr_wait_ms.
volatile uint8_t base_ms1 = 0;
volatile uint8_t base_ms2 = 0;

volatile uint16_t timer2_counter = 0;


/// Configure and start a timer to overflow every 'ms' milliseconds.
void tmr_setup_period(int timer, int ms) {
    if (ms <= 0 || ms > 200) {
        return;
    }

    uint16_t count = CALCULATE_COUNT_VAL(ms);

    if (timer == TIMER1) {
        base_ms1 = ms;
        T1CONbits.TON  = 0;
        TMR1           = 0;
        T1CONbits.TCKPS = TIMER_PRESCALER_256;
        PR1            = count;
        IFS0bits.T1IF  = 0;
        IEC0bits.T1IE  = 0;                      // polled, not interrupt-driven
        T1CONbits.TON  = 1;
    } else if (timer == TIMER2) {
        base_ms2 = ms;
        T2CONbits.TON  = 0;
        TMR2           = 0;
        T2CONbits.TCKPS = TIMER_PRESCALER_256;
        PR2            = count;
        IFS0bits.T2IF  = 0;
        IEC0bits.T2IE  = 0;
        T2CONbits.TON  = 1;
    } else {
        return;
    }
}


/// Wait until the timer period elapses; returns 1 if it had already expired.
int tmr_wait_period(int timer) {

    if (timer == TIMER1) {
        if(IFS0bits.T1IF == 1){
            IFS0bits.T1IF = 0;
            return 1;
        }
        while (IFS0bits.T1IF == 0);
        IFS0bits.T1IF = 0;
    }
    else if (timer == TIMER2)
    {
        if(IFS0bits.T2IF == 1){
            IFS0bits.T2IF = 0;
            return 1;
        }
        while (IFS0bits.T2IF == 0);
        IFS0bits.T2IF = 0;
    }
    else
    {
        return 1;
    }
    return 0;
}


/// Block for about 'ms' milliseconds (multiples of the timer base period).
void tmr_wait_ms(int timer, int ms)
{
    uint16_t steps = 0;
    if (timer == TIMER1)
        steps = floor(ms / base_ms1);
    else
        steps = floor(ms / base_ms2);

    for(uint16_t i = 0; i < steps; i++){
        tmr_wait_period(timer);
    }
}
