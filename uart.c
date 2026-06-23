/*
 * File:   uart.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "xc.h"
#include "uart.h"
#include "tasks.h"                  /// for pcref_speed / pcref_yaw

/// Buffer sizes (power-of-two for cheap modulo). At 9600 baud 8N1 (~960 B/s):
/// RX is drained at 50 Hz (~20 B between drains), TX is produced well below
/// 960 B/s, so both sizes leave a wide margin against overflow.
#define UART_TX_BUF_SIZE  256
#define UART_RX_BUF_SIZE  128


/// Byte circular buffer. Empty when head == tail; one slot kept free for full.
typedef struct {
    volatile char    *data;     /// storage
    uint16_t          size;     /// capacity (power of two)
    volatile uint8_t  head;     /// write index
    volatile uint8_t  tail;     /// read index
} circular_buffer_t;


/// Buffer storage and instances.
static volatile char rx_storage[UART_RX_BUF_SIZE];
static volatile char tx_storage[UART_TX_BUF_SIZE];

static circular_buffer_t rx_cb = { rx_storage, UART_RX_BUF_SIZE, 0, 0 };
static circular_buffer_t tx_cb = { tx_storage, UART_TX_BUF_SIZE, 0, 0 };

/// Parser instance shared with tasks.c.
parser_state pstate;

static void send_char(void);
static void handle_user_msg(void);


/// Bytes currently stored.
static uint16_t cb_count(const circular_buffer_t *cb)
{
    /// 8-bit wrap-around difference (cheaper than a head>=tail branch).
    return (uint8_t)(cb->head - cb->tail);
}

/// Push one byte; returns 0 if full.
static int cb_push(circular_buffer_t *cb, char b)
{
    uint8_t next = (uint8_t)(cb->head + 1);     /// natural 8-bit wrap
    if (next == cb->tail) return 0;
    cb->data[cb->head] = b;
    cb->head = next;
    return 1;
}

/// Pop one byte into *out; returns 0 if empty.
static int cb_pop(circular_buffer_t *cb, char *out)
{
    if (cb->head == cb->tail) return 0;
    *out = cb->data[cb->tail];
    cb->tail = (uint8_t)(cb->tail + 1);         /// natural 8-bit wrap
    return 1;
}


/// Configure UART1 for 9600 baud, 8-N-1 with interrupt-driven RX.
void setup_uart1() {

    TRISDbits.TRISD11   = 1;    /// RD11 input (RX)
    RPINR18bits.U1RXR   = 75;   /// RX <- RPI75 (RD11)
    TRISDbits.TRISD0    = 0;    /// RD0 output (TX)
    RPOR0bits.RP64R     = 1;    /// TX -> RP64 (RD0)

    U1BRG               = 468;  /// 9600 baud at FCY = 72 MHz, BRGH = 0
    U1MODEbits.BRGH     = 0;
    U1MODEbits.PDSEL    = 0b00;
    U1MODEbits.STSEL    = 0;
    U1MODEbits.UARTEN   = 1;
    U1STAbits.UTXEN     = 1;

    U1STAbits.UTXISEL0  = 0;    /// IF when a TX slot is free
    U1STAbits.UTXISEL1  = 0;

    IFS0bits.U1RXIF     = 0;
    IEC0bits.U1RXIE     = 1;
    IPC2bits.U1RXIP     = 1;

    IFS0bits.U1TXIF     = 0;
    IEC0bits.U1TXIE     = 0;    /// on only when TX buffer has data

    /// Start the parser at STATE_DOLLAR (state 0 has no switch case).
    pstate.state         = STATE_DOLLAR;
    pstate.index_type    = 0;
    pstate.index_payload = 0;
}


/// Queue a string into the TX buffer and start sending if the line is idle.
void send_string_uart1(char* msg)
{
    IEC0bits.U1TXIE = 0;                         /// pause TX ISR while filling
    for (uint16_t i = 0; msg[i] != '\0'; i++) {
        if (!cb_push(&tx_cb, msg[i])) break;     /// full: drop the rest
    }
    IEC0bits.U1TXIE = 1;
    if (tx_cb.head != tx_cb.tail && U1STAbits.TRMT == 1) {
        send_char();
    }
}


/// Act on a parsed message ($PCREF,speed,yawrate* only).
static void handle_user_msg()
{
    if (strncmp(pstate.msg_type, "PCREF", 5) == 0 && pstate.msg_type[5] == '\0')
    {
        int speed = extract_integer(pstate.msg_payload);
        int idx   = next_value(pstate.msg_payload, 0);
        int yaw   = extract_integer(pstate.msg_payload + idx);

        if (speed == -32768 || yaw == -32768) return;   /// malformed

        if (speed >  100) speed =  100;                  /// clamp to +/-100%
        if (speed < -100) speed = -100;
        if (yaw   >  100) yaw   =  100;
        if (yaw   < -100) yaw   = -100;

        pcref_speed = (int16_t)speed;   /// used by controlLoopTask while MOVING
        pcref_yaw   = (int16_t)yaw;
    }
}


/// Push buffered bytes into the TX FIFO until it is full or the buffer empties.
static void send_char()
{
    char b;
    IEC0bits.U1TXIE = 0;
    while (U1STAbits.UTXBF == 0 && cb_pop(&tx_cb, &b)) {
        U1TXREG = b;
    }
    if (tx_cb.head != tx_cb.tail) {     /// more left: keep ISR on
        IEC0bits.U1TXIE = 1;
    }
}


/// TX ISR: FIFO has room -> send more.
void __attribute__((__interrupt__, __auto_psv__)) _U1TXInterrupt() {
    IFS0bits.U1TXIF = 0;
    send_char();
}

/// RX ISR: drain the hardware FIFO into the RX buffer.
void __attribute__((__interrupt__, __auto_psv__)) _U1RXInterrupt() {
    IFS0bits.U1RXIF = 0;
    while (U1STAbits.URXDA == 1) {
        char received = U1RXREG;
        cb_push(&rx_cb, received);      /// dropped on overflow
    }
    if (U1STAbits.OERR) U1STAbits.OERR = 0;
}


/// Drain the RX buffer into the parser (main-loop priority).
void process_uart_rx() {
    char b;
    while (cb_pop(&rx_cb, &b)) {
        if (parse_byte(&pstate, b) == NEW_MESSAGE) {
            handle_user_msg();
        }
    }
}


/// $MBUF counts. Read-only (single-word reads), so safe from an ISR.
uint16_t uart_tx_count(void) { return cb_count(&tx_cb); }
uint16_t uart_rx_count(void) { return cb_count(&rx_cb); }
