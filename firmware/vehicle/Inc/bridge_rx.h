#ifndef BRIDGE_RX_H
#define BRIDGE_RX_H

#include "bridge_wire.h"

typedef struct {
    BridgeWireParser parser;
    uint32_t watchdog_ms;
    uint32_t last_arrival_ms;
    uint32_t last_sequence;
    uint8_t have_sequence;
    uint8_t active;
    uint32_t accepted;
    uint32_t rejected;
    uint32_t duplicates;
    uint32_t watchdog_stops;
} BridgeRx;

void bridge_rx_init(BridgeRx *rx, uint32_t watchdog_ms);

/* Feed one received byte with the local arrival time. Returns 1 only when a
 * fresh frame is accepted, 0 for an incomplete byte, and -1 for a rejected
 * or duplicate frame. Remote time_ms is metadata; freshness uses local time.
 */
int bridge_rx_feed(BridgeRx *rx, uint8_t byte, uint32_t arrival_ms,
                   BridgeWireFrame *out);

/* Returns 1 while a valid frame has arrived within the watchdog window. */
int bridge_rx_tick(BridgeRx *rx, uint32_t now_ms);

#endif
