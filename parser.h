/*
 * File:   parser.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef PARSER_H
#define PARSER_H

#define STATE_DOLLAR   (1)
#define STATE_TYPE     (2)
#define STATE_PAYLOAD  (3)

#define NEW_MESSAGE    (1)
#define NO_MESSAGE     (0)


/// State of the byte-by-byte message parser.
typedef struct {
    int   state;
    char  msg_type[6];      // command name (5 chars + '\0')
    char  msg_payload[100]; // payload (up to 99 chars + '\0')
    int   index_type;
    int   index_payload;
} parser_state;

/// Feed one byte into the parser; returns NEW_MESSAGE when a frame completes.
int parse_byte(parser_state* ps, char byte);

/// Convert a decimal string to int (-32768 on error).
int extract_integer(const char* str);

/// Index of the next comma-separated field in msg.
int next_value(const char* msg, int i);

#endif // PARSER_H
