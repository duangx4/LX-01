#include "bridge_wire.h"

#include <string.h>

static uint32_t load_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t load_i16_le(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0]) | ((uint16_t)p[1] << 8));
}

static void parser_resync(BridgeWireParser *parser)
{
    size_t index;
    for (index = 1; index < parser->used; ++index) {
        if (parser->bytes[index] == BRIDGE_WIRE_MAGIC) {
            memmove(parser->bytes, parser->bytes + index, parser->used - index);
            parser->used -= index;
            return;
        }
    }
    parser->used = 0;
}

uint32_t bridge_wire_crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    size_t i;
    for (i = 0; i < length; ++i) {
        uint32_t bit;
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

void bridge_wire_parser_reset(BridgeWireParser *parser)
{
    if (parser != 0) parser->used = 0;
}

int bridge_wire_feed(BridgeWireParser *parser, uint8_t byte, BridgeWireFrame *out)
{
    size_t expected;
    uint32_t received_crc;
    uint32_t calculated_crc;
    if (parser == 0 || out == 0) return -1;
    if (parser->used == 0 && byte != BRIDGE_WIRE_MAGIC) return 0;
    if (parser->used >= sizeof parser->bytes) {
        parser_resync(parser);
        return -1;
    }
    parser->bytes[parser->used++] = byte;
    if (parser->used < BRIDGE_WIRE_HEADER_SIZE) return 0;
    if (parser->bytes[0] != BRIDGE_WIRE_MAGIC || parser->bytes[1] != BRIDGE_WIRE_VERSION ||
        parser->bytes[2] < BRIDGE_WIRE_MOTION || parser->bytes[2] > BRIDGE_WIRE_HEARTBEAT ||
        parser->bytes[11] > BRIDGE_WIRE_MAX_PAYLOAD) {
        parser_resync(parser);
        return -1;
    }
    expected = BRIDGE_WIRE_HEADER_SIZE + parser->bytes[11] + BRIDGE_WIRE_CRC_SIZE;
    if (parser->used < expected) return 0;
    received_crc = load_u32_le(parser->bytes + expected - BRIDGE_WIRE_CRC_SIZE);
    calculated_crc = bridge_wire_crc32(parser->bytes, expected - BRIDGE_WIRE_CRC_SIZE);
    if (received_crc != calculated_crc) {
        parser_resync(parser);
        return -1;
    }
    out->type = parser->bytes[2];
    out->sequence = load_u32_le(parser->bytes + 3);
    out->time_ms = load_u32_le(parser->bytes + 7);
    out->length = parser->bytes[11];
    memcpy(out->payload, parser->bytes + BRIDGE_WIRE_HEADER_SIZE, out->length);
    parser->used = 0;
    return 1;
}

int bridge_wire_selftest(void)
{
    /* A motion frame with three opaque payload bytes. */
    uint8_t frame[BRIDGE_WIRE_HEADER_SIZE + 3u + BRIDGE_WIRE_CRC_SIZE] = {
        BRIDGE_WIRE_MAGIC, BRIDGE_WIRE_VERSION, BRIDGE_WIRE_MOTION,
        0x11, 0x00, 0x00, 0x00, 0xD2, 0x04, 0x00, 0x00, 3,
        0x01, 0x02, 0x03, 0, 0, 0, 0
    };
    BridgeWireParser parser;
    BridgeWireFrame out;
    bridge_wire_parser_reset(&parser);
    uint32_t crc = bridge_wire_crc32(frame, BRIDGE_WIRE_HEADER_SIZE + 3u);
    frame[15] = (uint8_t)crc;
    frame[16] = (uint8_t)(crc >> 8);
    frame[17] = (uint8_t)(crc >> 16);
    frame[18] = (uint8_t)(crc >> 24);
    for (size_t i = 0; i < sizeof frame; ++i)
        if (bridge_wire_feed(&parser, frame[i], &out) == 1)
            return out.type == BRIDGE_WIRE_MOTION && out.sequence == 0x11u &&
                   out.time_ms == 1234u && out.length == 3u &&
                   out.payload[0] == 1u && out.payload[2] == 3u;
    return 0;
}

int bridge_wire_decode_motion(const BridgeWireFrame *frame, BridgeWireMotion *motion)
{
    int32_t vx, vy, wz;
    if (frame == 0 || motion == 0 || frame->type != BRIDGE_WIRE_MOTION ||
        frame->length != 6U) return 0;
    vx = load_i16_le(frame->payload);
    vy = load_i16_le(frame->payload + 2);
    wz = load_i16_le(frame->payload + 4);
    if (vx < -500 || vx > 500 || vy < -500 || vy > 500 || wz < -3000 || wz > 3000)
        return 0;
    motion->vx_mm_s = (int16_t)vx;
    motion->vy_mm_s = (int16_t)vy;
    motion->wz_mrad_s = (int16_t)wz;
    return 1;
}
