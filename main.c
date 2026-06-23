/*
 * File:   main.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "xc.h"
#include "tasks.h"
#include "timer.h"
#include "scheduler.h"

#define NULL ((void*)0)
heartbeat schedInfo[MAX_TASKS];


int main(void) {

    configureBoard();

    // Heartbeat = 2 ms (500 Hz). N values below are in heartbeats.

    // 500 Hz: control loop (state machine + IR + PWM)
    schedInfo[0].n = 0;
    schedInfo[0].N = 1;
    schedInfo[0].f = (void (*)(void *))controlLoopTask;
    schedInfo[0].params = NULL;
    schedInfo[0].enable = 1;

    // 10 Hz: accelerometer + magnetometer acquisition
    schedInfo[1].n = 0;
    schedInfo[1].N = 50;
    schedInfo[1].f = (void (*)(void *))readAccelMag;
    schedInfo[1].params = NULL;
    schedInfo[1].enable = 1;

    // 10 Hz: roll/pitch/yaw (after readAccelMag in the same HB)
    schedInfo[2].n = 0;
    schedInfo[2].N = 50;
    schedInfo[2].f = (void (*)(void *))computeAngles;
    schedInfo[2].params = NULL;
    schedInfo[2].enable = 1;

    // 1 Hz: LED A0 heartbeat
    schedInfo[3].n = 0;
    schedInfo[3].N = 250;
    schedInfo[3].f = (void (*)(void *))toggleA0LED;
    schedInfo[3].params = NULL;
    schedInfo[3].enable = 1;

    // 1 Hz: state-dependent side lights
    schedInfo[4].n = 0;
    schedInfo[4].N = 250;
    schedInfo[4].f = (void (*)(void *))updateStateLights;
    schedInfo[4].params = NULL;
    schedInfo[4].enable = 1;

    // 50 Hz: UART RX parsing + RE9 buffer request
    schedInfo[5].n = 0;
    schedInfo[5].N = 10;
    schedInfo[5].f = (void (*)(void *))handleUserMsgs;
    schedInfo[5].params = NULL;
    schedInfo[5].enable = 1;

    // 1 Hz: $MBATT log
    schedInfo[6].n = 0;
    schedInfo[6].N = 500;
    schedInfo[6].f = (void (*)(void *))logBattery;
    schedInfo[6].params = NULL;
    schedInfo[6].enable = 1;

    // 10 Hz: $MDIST log
    schedInfo[7].n = 0;
    schedInfo[7].N = 50;
    schedInfo[7].f = (void (*)(void *))logDistance;
    schedInfo[7].params = NULL;
    schedInfo[7].enable = 1;

    // 10 Hz: $MANGLE log (same HB as the angle computation)
    schedInfo[8].n = 0;
    schedInfo[8].N = 50;
    schedInfo[8].f = (void (*)(void *))logAngles;
    schedInfo[8].params = NULL;
    schedInfo[8].enable = 1;

    while (1) {
        scheduler(schedInfo, n_tasks);
        tmr_wait_period(TIMER1);
    }
    return 0;
}
