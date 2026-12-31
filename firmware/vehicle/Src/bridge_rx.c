#include "bridge_rx.h"

#include <string.h>

static int elapsed(uint32_t now, uint32_t then, uint32_t limit)
{
    return (uint32_t)(now - then) <= limit;
}

void bridge_rx_init(BridgeRx *rx, uint32_t watchdog_ms)
{
    if (rx == 0) return;
    memset(rx, 0, sizeof *rx);
    rx->watchdog_ms = watchdog_ms;
    bridge_wire_parser_reset(&rx->parser);
}

int bridge_rx_feed(BridgeRx *rx, uint8_t byte, uint32_t arrival_ms,
                   BridgeWireFrame *out)
{
    int status;
    if (rx == 0 || out == 0 || rx->watchdog_ms == 0U) return -1;
    status = bridge_wire_feed(&rx->parser, byte, out);
    if (status <= 0) {
        if (status < 0) ++rx->rejected;
        return status;
    }
    /* After a silent watchdog interval a STOP can establish a new Pi process
       sequence. A stale motion cannot start an epoch. */
    uint32_t delta = out->sequence - rx->last_sequence;
    int idle_stop = out->type == BRIDGE_WIRE_STOP && out->length == 0U &&
                    !elapsed(arrival_ms, rx->last_arrival_ms, rx->watchdog_ms);
    if (rx->have_sequence && !idle_stop && (delta == 0U || delta >= 0x80000000U)) {
        ++rx->duplicates;
        rx->active = 0;
        return -1;
    }
    rx->have_sequence = 1U;
    rx->last_sequence = out->sequence;
    rx->last_arrival_ms = arrival_ms;
    rx->active = 1U;
    ++rx->accepted;
    return 1;
}

int bridge_rx_tick(BridgeRx *rx, uint32_t now_ms)
{
    if (rx == 0 || !rx->active || !rx->have_sequence ||
        !elapsed(now_ms, rx->last_arrival_ms, rx->watchdog_ms)) {
        if (rx != 0 && rx->active && rx->have_sequence) {
            rx->active = 0U;
            ++rx->watchdog_stops;
        }
        return 0;
    }
    return 1;
}
