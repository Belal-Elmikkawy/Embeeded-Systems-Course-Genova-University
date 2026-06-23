/*
 * File:   parser.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "parser.h"


/// Feed one byte into the $TYPE,payload* state machine.
int parse_byte(parser_state* ps, char byte) {
    switch (ps->state) {

        case STATE_DOLLAR:
            if (byte == '$') {
                ps->state      = STATE_TYPE;
                ps->index_type = 0;
            }
            break;

        case STATE_TYPE:
            if (byte == ',') {
                ps->state         = STATE_PAYLOAD;
                ps->msg_type[ps->index_type] = '\0';
                ps->index_payload = 0;
            } else if (ps->index_type >= 5) {
                ps->state      = STATE_DOLLAR;      // name too long
                ps->index_type = 0;
            } else if (byte == '*') {
                ps->state = STATE_DOLLAR;           // frame with no payload
                ps->msg_type[ps->index_type] = '\0';
                ps->msg_payload[0]           = '\0';
                return NEW_MESSAGE;
            } else {
                ps->msg_type[ps->index_type] = byte;
                ps->index_type++;
            }
            break;

        case STATE_PAYLOAD:
            if (byte == '*') {
                ps->state = STATE_DOLLAR;           // end of frame
                ps->msg_payload[ps->index_payload] = '\0';
                return NEW_MESSAGE;
            } else if (ps->index_payload >= 99) {
                ps->state         = STATE_DOLLAR;   // payload too long
                ps->index_payload = 0;
            } else {
                ps->msg_payload[ps->index_payload] = byte;
                ps->index_payload++;
            }
            break;
    }
    return NO_MESSAGE;
}


/// String to int with strict validation (-32768 if invalid).
int extract_integer(const char* str) {
    int i = 0, number = 0, sign = 1;
    int has_digits = 0;

    if      (str[i] == '-') { sign = -1; i++; }
    else if (str[i] == '+') {             i++; }

    while (str[i] != ',' && str[i] != '\0') {
        if (str[i] < '0' || str[i] > '9') {
            return -32768;
        }
        number     = number * 10 + (str[i] - '0');
        has_digits = 1;
        i++;
    }

    if (!has_digits) return -32768;

    return sign * number;
}

/// Skip to the start of the next comma-separated field.
int next_value(const char* msg, int i) {
    while (msg[i] != ',' && msg[i] != '\0') { i++; }
    if (msg[i] == ',')
        i++;
    return i;
}
