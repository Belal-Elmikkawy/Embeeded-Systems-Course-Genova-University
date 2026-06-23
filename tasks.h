/*
 * File:   tasks.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef TASKS_H
#define	TASKS_H

#include <xc.h>
#include <stdint.h>


// Samples averaged for accelerometer / magnetometer.
#define ACCEL_BUF_SIZE             5

// Heartbeat period: 500 Hz -> 2 ms.
#define HEARTBEAT_MS               2

// IR threshold (cm) to enter obstacle avoidance.
#define IR_THRESHOLD_CM            30

// OA timing (in heartbeats) and retry limit.
#define OA_ROTATE_TICKS            500   // ~1 s rotation (~90 deg)
#define OA_FORWARD_TICKS          1000   // 2 s forward
#define OA_MAX_ATTEMPTS              3

// Speed / yaw used internally during OA.
#define OA_FWD_SPEED                60
#define OA_ROT_YAW                  60

// RE8 / RE9 debounce: 25 HBs @ 500 Hz = 50 ms.
#define BUTTON_DEBOUNCE_TICKS       25


// Main state machine.
typedef enum STATE
{
    HALTED,
    MOVING,
    OBSTACLE_AVOIDANCE
} STATE;

// Obstacle-avoidance sub-state.
typedef enum OA_PHASE
{
    OA_PHASE_IDLE,
    OA_PHASE_ROTATE_CW,
    OA_PHASE_FORWARD,
    OA_PHASE_ROTATE_CCW
} OA_PHASE;


// Latest PCREF from the UART (written by uart.c); only state shared across files.
extern volatile int16_t   pcref_speed;
extern volatile int16_t   pcref_yaw;


/// Board / peripheral setup.
void configureBoard();

/// 500 Hz: state machine, IR read, PWM update.
void controlLoopTask();

/// 10 Hz: sensor acquisition, angle computation, logging.
void readAccelMag();
void computeAngles();
void logBattery();
void logDistance();
void logAngles();

/// 1 Hz: heartbeat LED + side lights.
void toggleA0LED();
void updateStateLights();

/// 50 Hz: parse RX and service the RE9 request.
void handleUserMsgs();

/// Send $MBUF,tx,rx*.
void sendBufferStatus();

/// State-entry helpers.
void enterHalted();
void enterMoving();
void enterObstacleAvoidance();

#endif	/* TASKS_H */
