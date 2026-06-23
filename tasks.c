/*
 * File:   tasks.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "tasks.h"
#include "spi.h"
#include "ADC.h"
#include "uart.h"
#include "parser.h"
#include "timer.h"
#include "pwm.h"
#include <string.h>
#include <stdio.h>
#include <math.h>


// Accelerometer + magnetometer sample buffers (averaged before angle calc).
static int16_t  accel_buffer[ACCEL_BUF_SIZE][3];
static int16_t  mag_buffer[ACCEL_BUF_SIZE][3];
static uint8_t  accel_buf_head = 0;
static uint8_t  mag_buf_head   = 0;

static float    avg_ax, avg_ay, avg_az;
static float    avg_mx, avg_my, avg_mz;

// Orientation angles (deg), refreshed at 10 Hz.
static volatile float roll_deg  = 0;
static volatile float pitch_deg = 0;
static volatile float yaw_deg   = 0;

// Latest sensor / battery readings.
static float    IR_distance_cm  = 1000.0;
static double   vbattery        = 0.0;

// State machine bookkeeping.
static volatile STATE    carState       = HALTED;
static volatile OA_PHASE oaPhase        = OA_PHASE_IDLE;
static volatile uint16_t oaPhaseCounter = 0;
static volatile uint8_t  oaAttempts     = 0;

// Setpoints pushed to the motors each tick.
static volatile int16_t  speed_ref      = 0;
static volatile int16_t  yawrate_ref    = 0;

// Latest PCREF (written by uart.c) - the only cross-module globals.
volatile int16_t  pcref_speed    = 0;
volatile int16_t  pcref_yaw      = 0;

// Button debounce counters / pending flags.
static volatile uint16_t re8_debounce   = 0;
static volatile uint16_t re9_debounce   = 0;
static volatile uint8_t  re9_pending    = 0;

// $MBUF counts, captured in the RE9 ISR at the moment of the press.
static volatile uint16_t mbuf_tx_snapshot = 0;
static volatile uint16_t mbuf_rx_snapshot = 0;

// 1 Hz blink phase for the side lights.
static   uint8_t  lights_state   = 0;


static void applyMotionForState(void);
static void serviceObstacleAvoidance(void);


/// Set up timers, peripherals, I/O and the two button interrupts.
void configureBoard(){
    carState = HALTED;
    tmr_setup_period(TIMER1, HEARTBEAT_MS);                     // 500 Hz main loop
    tmr_setup_period(TIMER2, 1);                                // 1 ms timer for waits

    OCx_PWM_Init();
    setupADC(1, 1);
    setScanSeqMode();
    setup_spi();
    setup_mag();
    setup_uart1();

    // Analog off by default, then re-enable only the ADC pins.
    ANSELA = ANSELB = ANSELC = ANSELD = ANSELE = ANSELG = 0x0000;
    setAnalogPins();
    setScanPorts();

    // Status / state lights and beam headlights.
    TRISAbits.TRISA0 = 0;  LATAbits.LATA0 = 0;                  // LD1 (heartbeat)
    TRISBbits.TRISB8 = 0;  LATBbits.LATB8 = 0;                  // left side lights
    TRISFbits.TRISF1 = 0;  LATFbits.LATF1 = 0;                  // right side lights
    TRISFbits.TRISF0 = 0;  LATFbits.LATF0 = 0;                  // brakes
    TRISGbits.TRISG1 = 0;  LATGbits.LATG1 = 0;                  // low intensity lights
    TRISAbits.TRISA7 = 0;  LATAbits.LATA7 = 0;                  // beam headlights

    // RE8 (start/stop) -> INT1, negative edge.
    TRISEbits.TRISE8       = 1;
    RPINR0bits.INT1R       = 0b1011000;
    INTCON2bits.INT1EP     = 1;
    IFS1bits.INT1IF        = 0;
    IEC1bits.INT1IE        = 1;

    // RE9 ($MBUF request) -> INT2, negative edge.
    TRISEbits.TRISE9       = 1;
    RPINR1bits.INT2R       = 0b1011001;
    INTCON2bits.INT2EP     = 1;
    IFS1bits.INT2IF        = 0;
    IEC1bits.INT2IE        = 1;
}


/// Average the last ACCEL_BUF_SIZE accelerometer/magnetometer samples.
static void calculate_averages(){
    int32_t sa_x=0, sa_y=0, sa_z=0;
    int32_t sm_x=0, sm_y=0, sm_z=0;
    for (uint8_t i = 0; i < ACCEL_BUF_SIZE; i++) {
        sa_x += accel_buffer[i][0];
        sa_y += accel_buffer[i][1];
        sa_z += accel_buffer[i][2];
        sm_x += mag_buffer[i][0];
        sm_y += mag_buffer[i][1];
        sm_z += mag_buffer[i][2];
    }
    avg_ax = (float)sa_x / ACCEL_BUF_SIZE;
    avg_ay = (float)sa_y / ACCEL_BUF_SIZE;
    avg_az = (float)sa_z / ACCEL_BUF_SIZE;
    avg_mx = (float)sm_x / ACCEL_BUF_SIZE;
    avg_my = (float)sm_y / ACCEL_BUF_SIZE;
    avg_mz = (float)sm_z / ACCEL_BUF_SIZE;
}


/// 10 Hz: sample accelerometer + magnetometer and refresh averages.
void readAccelMag()
{
    Acc_read(&accel_buffer[accel_buf_head][0],
             &accel_buffer[accel_buf_head][1],
             &accel_buffer[accel_buf_head][2]);
    accel_buf_head = (accel_buf_head + 1) % ACCEL_BUF_SIZE;

    mag_read_xyz(&mag_buffer[mag_buf_head][0],
                 &mag_buffer[mag_buf_head][1],
                 &mag_buffer[mag_buf_head][2]);
    mag_buf_head = (mag_buf_head + 1) % ACCEL_BUF_SIZE;

    calculate_averages();
}


/// 10 Hz: roll/pitch from accel, tilt-compensated yaw from mag.
void computeAngles()
{
    roll_deg  = atan2(avg_ay, avg_az) * 180.0 / M_PI;
    pitch_deg = atan2(-avg_ax,
                      sqrt(avg_ay*avg_ay + avg_az*avg_az)) * 180.0 / M_PI;

    float cr = cos(roll_deg  * M_PI / 180.0);
    float sr = sin(roll_deg  * M_PI / 180.0);
    float cp = cos(pitch_deg * M_PI / 180.0);
    float sp = sin(pitch_deg * M_PI / 180.0);
    float Xh = avg_mx * cp + avg_mz * sp;
    float Yh = avg_mx * sr * sp + avg_my * cr - avg_mz * sr * cp;
    yaw_deg  = atan2(Yh, Xh) * 180.0 / M_PI;
}


/// 500 Hz: read ADC, run the state machine, update the PWM.
void controlLoopTask()
{
    if (AD1CON1bits.DONE) {
        AD1CON1bits.DONE = 0;
        vbattery       = readVBat();
        IR_distance_cm = readIRDist();
    }

    if (re8_debounce > 0) re8_debounce--;
    if (re9_debounce > 0) re9_debounce--;

    switch (carState)
    {
        case HALTED:
            speed_ref = 0; yawrate_ref = 0;
            break;

        case MOVING:
            speed_ref   = pcref_speed;          // apply latest PCREF
            yawrate_ref = pcref_yaw;
            if (IR_distance_cm <= IR_THRESHOLD_CM) {
                enterObstacleAvoidance();
                serviceObstacleAvoidance();     // first OA setpoint this tick
            }
            break;

        case OBSTACLE_AVOIDANCE:
            serviceObstacleAvoidance();
            break;
    }

    applyMotionForState();
}


/// OA sub-state machine: rotate CW ~90 deg, forward 2 s, rotate back.
static void serviceObstacleAvoidance(void)
{
    oaPhaseCounter++;

    switch (oaPhase) {
        case OA_PHASE_ROTATE_CW:
            speed_ref   = 0;
            yawrate_ref = -OA_ROT_YAW;          // negative = clockwise
            if (oaPhaseCounter >= OA_ROTATE_TICKS) {
                oaPhase        = OA_PHASE_FORWARD;
                oaPhaseCounter = 0;
            }
            break;

        case OA_PHASE_FORWARD:
            if (IR_distance_cm <= IR_THRESHOLD_CM) {    // obstacle during the 2 s -> halt
                enterHalted();
                return;
            }
            speed_ref   = OA_FWD_SPEED;
            yawrate_ref = 0;
            if (oaPhaseCounter >= OA_FORWARD_TICKS) {
                oaPhase        = OA_PHASE_ROTATE_CCW;
                oaPhaseCounter = 0;
            }
            break;

        case OA_PHASE_ROTATE_CCW:
            speed_ref   = 0;
            yawrate_ref = OA_ROT_YAW;           // positive = anticlockwise
            if (oaPhaseCounter >= OA_ROTATE_TICKS) {
                if (IR_distance_cm > IR_THRESHOLD_CM) {     // clear -> resume
                    enterMoving();
                } else if (oaAttempts >= OA_MAX_ATTEMPTS) { // give up -> halt
                    enterHalted();
                } else {
                    oaAttempts++;                            // retry
                    oaPhase        = OA_PHASE_ROTATE_CW;
                    oaPhaseCounter = 0;
                }
            }
            break;

        case OA_PHASE_IDLE:
        default:
            enterHalted();
            break;
    }
}


/// Push the current setpoints onto the PWM duty cycles.
static void applyMotionForState(void)
{
    if (carState == HALTED) {
        Pause_PWM();
        return;
    }
    move_motors(speed_ref, yawrate_ref);
    setMotorPWM();
}


/// State-entry helpers (centralise side effects + lights).
void enterHalted()
{
    carState       = HALTED;
    oaPhase        = OA_PHASE_IDLE;
    oaPhaseCounter = 0;
    oaAttempts     = 0;
    speed_ref      = 0;
    yawrate_ref    = 0;
    Pause_PWM();
    LATGbits.LATG1 = 0;
}

void enterMoving()
{
    carState       = MOVING;
    oaPhase        = OA_PHASE_IDLE;
    oaPhaseCounter = 0;
    oaAttempts     = 0;
    LATBbits.LATB8 = 0;     // side lights off, low intensity on
    LATFbits.LATF1 = 0;
    LATGbits.LATG1 = 1;
}

void enterObstacleAvoidance()
{
    carState       = OBSTACLE_AVOIDANCE;
    oaPhase        = OA_PHASE_ROTATE_CW;
    oaPhaseCounter = 0;
    oaAttempts     = 1;    // counts the manoeuvre just started
    LATBbits.LATB8 = 0;    // left off; right blinks via updateStateLights
    LATGbits.LATG1 = 1;
}


/// 1 Hz: toggle the heartbeat LED.
void toggleA0LED()
{
    LATAbits.LATA0 = !LATAbits.LATA0;
}


/// 1 Hz: side lights per state (HALTED both blink, MOVING off, OA right blinks).
void updateStateLights()
{
    lights_state = !lights_state;
    switch (carState) {
        case HALTED:
            LATBbits.LATB8 = lights_state;
            LATFbits.LATF1 = lights_state;
            LATGbits.LATG1 = 0;
            break;

        case MOVING:
            LATBbits.LATB8 = 0;
            LATFbits.LATF1 = 0;
            LATGbits.LATG1 = 1;
            break;

        case OBSTACLE_AVOIDANCE:
            LATBbits.LATB8 = 0;
            LATFbits.LATF1 = lights_state;
            LATGbits.LATG1 = 1;
            break;
    }
}


/// RE8 ISR: toggle HALTED <-> MOVING; from OA always go HALTED.
void __attribute__((interrupt, auto_psv)) _INT1Interrupt(void)
{
    IFS1bits.INT1IF = 0;

    if (re8_debounce != 0) return;              // still bouncing
    re8_debounce = BUTTON_DEBOUNCE_TICKS;

    if      (carState == HALTED) enterMoving();
    else if (carState == MOVING) enterHalted();
    else                         enterHalted();
}


/// RE9 ISR: snapshot TX/RX counts now and request a $MBUF reply.
void __attribute__((interrupt, auto_psv)) _INT2Interrupt(void)
{
    IFS1bits.INT2IF = 0;

    if (re9_debounce != 0) return;
    re9_debounce = BUTTON_DEBOUNCE_TICKS;

    // Capture counts at the press; reading after the main-loop drain would give rx ~ 0.
    mbuf_tx_snapshot = uart_tx_count();
    mbuf_rx_snapshot = uart_rx_count();
    re9_pending  = 1;
}


/// Send $MBUF,tx,rx* using the counts captured in the RE9 ISR.
void sendBufferStatus()
{
    if (!re9_pending) return;
    re9_pending = 0;

    // Each snapshot is a single 16-bit word, so reads are atomic on this
    // core - no need to mask INT2 while we copy them out.
    uint16_t tx = mbuf_tx_snapshot;
    uint16_t rx = mbuf_rx_snapshot;

    char msg[24];
    sprintf(msg, "$MBUF,%u,%u*", tx, rx);
    send_string_uart1(msg);
}


/// 50 Hz: parse pending RX and service an RE9 request.
void handleUserMsgs()
{
    process_uart_rx();
    sendBufferStatus();
}


/// 1 Hz: $MBATT,v_batt*
void logBattery()
{
    char msg[20];
    sprintf(msg, "$MBATT,%.2f*", vbattery);
    send_string_uart1(msg);
}

/// 10 Hz: $MDIST,distance*
void logDistance()
{
    char msg[20];
    sprintf(msg, "$MDIST,%d*", (int)IR_distance_cm);
    send_string_uart1(msg);
}

/// 10 Hz: $MANGLE,roll,pitch,yaw*
void logAngles()
{
    char msg[40];
    sprintf(msg, "$MANGLE,%d,%d,%d*",
            (int)roll_deg, (int)pitch_deg, (int)yaw_deg);
    send_string_uart1(msg);
}
