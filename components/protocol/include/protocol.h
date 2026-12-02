#ifndef PROTOCOL_H
#define PROTOCOL_H

// frame parser for the app protocol (see PROTOCOL.md)
// AA | TYPE | LEN | PAYLOAD | CRC8
// pure C, no ESP stuff, so it can be tested on a PC too

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define PROTO_START       0xAA
#define PROTO_MAX_PAYLOAD 32

// frame types from the app
#define MSG_SET_MODE   0x01
#define MSG_DRIVE      0x02
#define MSG_STOP       0x03
#define MSG_HEARTBEAT  0x04
#define MSG_PARAM      0x05
#define MSG_PING       0x06

// frame types from the robot
#define MSG_TELEMETRY  0x81

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} frame_t;

// CRC-8/SMBUS (poly 0x07, init 0x00), check: "123456789" -> 0xF4
uint8_t protocol_crc8(const uint8_t *data, size_t len);

// start looking for a new frame
void protocol_reset(void);

// give the parser one byte, returns true when a full frame with good CRC is in *out
bool protocol_feed(uint8_t byte, frame_t *out);

#endif
