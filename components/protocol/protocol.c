#include <string.h>
#include "protocol.h"

// parser state = which byte of the frame we are waiting for
typedef enum {
    WAIT_START,
    WAIT_TYPE,
    WAIT_LEN,
    WAIT_PAYLOAD,
    WAIT_CRC
} parse_state_t;

static parse_state_t state = WAIT_START;
static frame_t ramka;      // frame being built
static uint8_t idx;        // how many payload bytes we have

uint8_t protocol_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];

        for (size_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc = crc << 1;
            }
        }
    }

    return crc;
}

void protocol_reset(void)
{
    state = WAIT_START;
    idx = 0;
}

bool protocol_feed(uint8_t byte, frame_t *out)
{
    switch (state) {
    case WAIT_START:
        // skip junk until the start byte
        if (byte == PROTO_START) {
            state = WAIT_TYPE;
        }
        break;

    case WAIT_TYPE:
        ramka.type = byte;
        state = WAIT_LEN;
        break;

    case WAIT_LEN:
        if (byte > PROTO_MAX_PAYLOAD) {
            // cant be a real frame, start over
            protocol_reset();
            break;
        }
        ramka.len = byte;
        idx = 0;
        // frames like HEARTBEAT have no payload
        state = (byte == 0) ? WAIT_CRC : WAIT_PAYLOAD;
        break;

    case WAIT_PAYLOAD:
        ramka.payload[idx++] = byte;
        if (idx == ramka.len) {
            state = WAIT_CRC;
        }
        break;

    case WAIT_CRC: {
        // crc is over type + len + payload, so put them next to each other
        uint8_t tmp[2 + PROTO_MAX_PAYLOAD];
        tmp[0] = ramka.type;
        tmp[1] = ramka.len;
        memcpy(&tmp[2], ramka.payload, ramka.len);

        protocol_reset();

        if (protocol_crc8(tmp, 2 + ramka.len) == byte) {
            *out = ramka;
            return true;
        }
        // bad crc, frame is dropped
        break;
    }
    }

    return false;
}