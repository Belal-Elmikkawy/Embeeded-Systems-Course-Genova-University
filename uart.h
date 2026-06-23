/*
 * File:   uart.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef UART_H
#define UART_H

#include <xc.h>
#include <stdint.h>
#include "parser.h"
#include <string.h>

/// Parser instance shared with tasks.c.
extern parser_state pstate;

/// Init UART1 (pins, 9600 baud, RX interrupt).
void setup_uart1();

/// Queue a string into the TX circular buffer.
void send_string_uart1(char* msg);

/// Drain the RX buffer and feed the parser.
void process_uart_rx();

/// Bytes currently buffered in TX / RX (safe from an ISR).
uint16_t uart_tx_count(void);
uint16_t uart_rx_count(void);

#endif // UART_H
