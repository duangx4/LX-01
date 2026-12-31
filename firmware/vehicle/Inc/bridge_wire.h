#ifndef BRIDGE_WIRE_H
#define BRIDGE_WIRE_H

#include <stddef.h>
#include <stdint.h>

#define BRIDGE_WIRE_MAGIC 0xA5u
#define BRIDGE_WIRE_VERSION 1u
#define BRIDGE_WIRE_MAX_PAYLOAD 32u
#define BRIDGE_WIRE_HEADER_SIZE 12u
#define BRIDGE_WIRE_CRC_SIZE 4u

enum BridgeWireType {
    BRIDGE_WIRE_MOTION = 1,
    BRIDGE_WIRE_STOP = 2,
    BRIDGE_WIRE_HEARTBEAT = 3,
};

typedef struct {
    uint8_t type;
    uint32_t sequence;
    uint32_t time_ms;
    uint8_t length;
    uint8_t payload[BRIDGE_WIRE_MAX_PAYLOAD];
} BridgeWireFrame;

typedef struct {
    int16_t vx_mm_s;
    int16_t vy_mm_s;
    int16_t wz_mrad_s;
} BridgeWireMotion;

typedef struct {
    uint8_t bytes[BRIDGE_WIRE_HEADER_SIZE + BRIDGE_WIRE_MAX_PAYLOAD + BRIDGE_WIRE_CRC_SIZE];
    size_t used;
} BridgeWireParser;

void bridge_wire_parser_reset(BridgeWireParser *parser);

/* Feed one byte. Returns 1 for a complete frame, 0 while incomplete, -1 for
 * a rejected frame (CRC/schema). The parser resynchronizes on the next byte. */
int bridge_wire_feed(BridgeWireParser *parser, uint8_t byte, BridgeWireFrame *out);

uint32_t bridge_wire_crc32(const uint8_t *data, size_t length);

/* Host-independent smoke vectors used by the diagnostic selftest command. */
int bridge_wire_selftest(void);

int bridge_wire_decode_motion(const BridgeWireFrame *frame, BridgeWireMotion *motion);

#endif
