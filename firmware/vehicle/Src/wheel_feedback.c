#include "wheel_feedback.h"
#include "bridge_wire.h"
#include "diag_protocol.h"

static const uint8_t nodes[4] = {1, 3, 2, 4}; /* FL, FR, RL, RR */

static void put_u32(uint8_t *dst, uint32_t v)
{
    for (unsigned int i = 0; i < 4U; ++i) dst[i] = (uint8_t)(v >> (8U*i));
}

static void report(WheelPoll *p, uint32_t now, void (*publish)(const uint8_t *))
{
    uint8_t wire[WHEEL_REPORT_SIZE] = {BRIDGE_WIRE_MAGIC, BRIDGE_WIRE_VERSION, 16U};
    put_u32(wire + 3, p->sequence++);
    put_u32(wire + 7, now);
    wire[11] = 22U;
    for (unsigned int i = 0; i < 4U; ++i) {
        uint32_t age = now - p->sampled_ms[i];
        uint8_t *entry = wire + 14U + 5U*i;
        if (!(p->valid & (1U << i)) || age > WHEEL_MAX_AGE_MS) {
            entry[0] = 255U;
            continue;
        }
        wire[12] |= (uint8_t)(1U << i);
        if (p->count[i] < 0) wire[13] |= (uint8_t)(1U << i);
        entry[0] = (uint8_t)age;
        put_u32(entry + 1, (uint32_t)(p->count[i] < 0 ? -p->count[i] : p->count[i]));
    }
    /* Slot zero is the oldest sample. Freeze it before the next slot zero
       replaces sampled_ms[0], even if UART is busy and drops this report. */
    p->report_complete = wire[12] == 0x0FU;
    if (p->report_complete) {
        for (unsigned int i = 0; i < 4U; ++i) p->report_count[i] = p->count[i];
    }
    p->oldest_report_ms = p->sampled_ms[0];
    put_u32(wire + WHEEL_REPORT_SIZE - 4U, bridge_wire_crc32(wire, WHEEL_REPORT_SIZE - 4U));
    publish(wire);
}

int wheel_poll_ready(const WheelPoll *p, uint32_t now)
{
    return p->report_complete && now - p->oldest_report_ms <= WHEEL_MAX_AGE_MS;
}

void wheel_poll_restart(WheelPoll *p)
{
    if (p->started) ++p->sequence;
    p->report_complete = 0U;
    p->started = p->pending = p->next = p->valid = 0U;
}

void wheel_poll_tick(WheelPoll *p, uint32_t now,
                     int (*query)(const VehicleZdtCanFrame *), void (*publish)(const uint8_t *))
{
    if (p->started && now - p->slot_ms < 10U) return;
    if (p->started && p->next == 0U) {
        report(p, now, publish);
        p->valid = 0U;
    }
    VehicleZdtCanFrame tx = {.ext_id = (uint32_t)nodes[p->next] << 8,
                              .dlc = 2U, .data = {0x36U, 0x6BU}};
    p->pending = query(&tx) ? (uint8_t)(p->next + 1U) : 0U;
    p->next = (uint8_t)((p->next + 1U) % 4U);
    p->slot_ms = now;
    p->started = 1U;
}

void wheel_poll_response(WheelPoll *p, uint32_t now, uint32_t ext_id,
                         const uint8_t data[8], uint32_t dlc)
{
    if (p->pending == 0U || now - p->slot_ms >= 10U) return;
    unsigned int i = p->pending - 1U;
    DiagValue value;
    const DiagRead *field = diag_read_find("position");
    if (ext_id != (uint32_t)nodes[i] << 8 || !diag_decode(field, data, dlc, &value)) return;
    p->count[i] = value.value;
    p->sampled_ms[i] = now;
    p->valid |= (uint8_t)(1U << i);
    p->pending = 0U;
}
