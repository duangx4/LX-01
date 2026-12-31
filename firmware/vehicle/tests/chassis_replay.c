/* Run the deployed byte receiver/watchdog/mixer with a recording CAN sink. */
#include <stdio.h>
#include <string.h>
#include "vehicle_chassis.h"
#include "wheel_feedback.h"

static unsigned int fail_node;

/* Host-only ideal drives, indexed by CAN node, not by mixer slot. Integrate
   signed RPM in count*60000 units so that rounding does not erase low speeds. */
static struct {
    int enabled;
    uint32_t now;
    unsigned int queried, jammed, frozen;
    int rpm[5];
    int64_t shaft[5], encoder[5];
} plant;

static void advance(uint32_t now)
{
    uint32_t dt = now - plant.now;
    for (unsigned int n = 1; n <= 4; ++n) {
        if (n != plant.jammed) plant.shaft[n] += (int64_t)plant.rpm[n] * 65536 * dt;
        if (n != plant.frozen) plant.encoder[n] = plant.shaft[n] / 60000;
    }
    plant.now = now;
}

static int accept_drive(unsigned int node, const VehicleZdtCanFrame *frame)
{
    const uint8_t *d = frame->data;
    if (!node || node > 4U || frame->ext_id != (node << 8)) return 0;
    if (frame->dlc == 2U && d[0] == 0x36 && d[1] == 0x6B) {
        plant.queried = node;
    } else if (frame->dlc == 4U && memcmp(d, "\xFE\x98\x00\x6B", 4) == 0) {
        plant.rpm[node] = 0;
    } else if (frame->dlc == 7U && d[0] == 0xF6 && d[1] <= 1U && d[2] == 0U &&
               d[3] && d[3] <= 20U && d[4] == 10U && !d[5] && d[6] == 0x6B) {
        plant.rpm[node] = d[1] ? -d[3] : d[3];
    } else return 0;
    return 1;
}

static void sample(WheelPoll *poll, uint32_t now)
{
    unsigned int node = plant.queried;
    if (!node) return;
    plant.queried = 0U;
    int64_t count = plant.encoder[node];
    uint32_t mag = (uint32_t)(count < 0 ? -count : count);
    uint8_t data[8] = {0x36, (uint8_t)(count < 0), (uint8_t)(mag >> 24), (uint8_t)(mag >> 16),
                       (uint8_t)(mag >> 8), (uint8_t)mag, 0x6B};
    wheel_poll_response(poll, now, node << 8, data, 7U);
}

static int capture(const VehicleZdtCanFrame *frame)
{
    unsigned int node = (unsigned int)(frame->ext_id >> 8);
    printf(" %u/", node);
    for (unsigned int i = 0; i < frame->dlc; ++i) printf("%02X", frame->data[i]);
    return node != fail_node && (!plant.enabled || accept_drive(node, frame));
}

static void publish(const uint8_t *wire)
{
    printf(" REPORT/");
    for (unsigned int i = 0; i < WHEEL_REPORT_SIZE; ++i) printf("%02X", wire[i]);
}

int main(void)
{
    VehicleChassis car;
    WheelPoll poll = {0};
    char command[12];
    unsigned long now;
    vehicle_chassis_init(&car);
    while (scanf("%11s %lu", command, &now) == 2) {
        if (strcmp(command, "plant") == 0) {
            plant.enabled = 1;
            plant.now = (uint32_t)now;
        } else if (strcmp(command, "advance") == 0) {
            advance((uint32_t)now);
        } else if (strcmp(command, "jam") == 0) {
            plant.jammed = (unsigned int)now;
        } else if (strcmp(command, "freeze") == 0) {
            plant.frozen = (unsigned int)now;
        } else if (strcmp(command, "sample") == 0) {
            advance((uint32_t)now);
            sample(&poll, (uint32_t)now);
        } else if (strcmp(command, "inspect") == 0) {
            advance((uint32_t)now);
            printf(" FAULTS %u\n", (unsigned int)car.latched_faults);
            printf(" SHAFT");
            for (unsigned int i = 1; i <= 4; ++i)
                printf(" %lld", (long long)(plant.shaft[i] / 60000));
            puts("");
        } else if (strcmp(command, "estop") == 0) {
            vehicle_chassis_estop(&car);
        } else if (strcmp(command, "reset") == 0) {
            vehicle_chassis_init(&car);
            wheel_poll_restart(&poll);
            plant.queried = 0U;
        } else if (strcmp(command, "byte") == 0) {
            unsigned int byte;
            if (scanf("%x", &byte) != 1 || byte > 255U) return 1;
            vehicle_chassis_feed(&car, (uint8_t)byte, (uint32_t)now);
        } else if (strcmp(command, "tick") == 0 || strcmp(command, "unit") == 0) {
            if (plant.enabled) advance((uint32_t)now);
            /* Isolated command-path tests inject a good snapshot. Integrated
               tests use tick with the real poll/reply state, as on the F405. */
            const WheelPoll snapshot = {.report_complete = 1U, .oldest_report_ms = (uint32_t)now - 35U};
            const WheelPoll *feedback = strcmp(command, "unit") == 0 ? &snapshot : &poll;
            int ok = vehicle_chassis_tick(&car, (uint32_t)now, feedback, capture);
            printf(" %s\n", ok ? "OK" : "FAIL");
        } else if (strcmp(command, "reopen") == 0) {
            plant.queried = 0U;
            wheel_poll_restart(&poll);
        } else if (strcmp(command, "poll") == 0) {
            plant.queried = 0U;
            wheel_poll_tick(&poll, (uint32_t)now, capture, publish);
            puts(" OK");
        } else if (strcmp(command, "reply") == 0) {
            uint8_t data[8];
            unsigned int id, length;
            if (scanf("%x %u", &id, &length) != 2 || length > 8U) return 1;
            for (unsigned int i = 0; i < length; ++i) {
                unsigned int byte;
                if (scanf("%x", &byte) != 1 || byte > 255U) return 1;
                data[i] = (uint8_t)byte;
            }
            wheel_poll_response(&poll, (uint32_t)now, id, data, length);
        } else if (strcmp(command, "uartfault") == 0) {
            vehicle_chassis_rx_fault(&car);
        } else if (strcmp(command, "failnode") == 0) {
            fail_node = (unsigned int)now;
        } else {
            return 1;
        }
    }
    return 0;
}
