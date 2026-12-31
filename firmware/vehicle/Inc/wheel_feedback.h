#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H

#include <stdint.h>
#include "vehicle_zdt_frame.h"

#define WHEEL_REPORT_SIZE 38U
#define WHEEL_MAX_AGE_MS 100U

typedef struct {
    int64_t count[4];
    int64_t report_count[4]; /* Last complete round, never mixed with pending replies. */
    uint32_t sampled_ms[4];
    uint32_t slot_ms, sequence;
    uint32_t oldest_report_ms;
    uint8_t report_complete;
    uint8_t next, pending, valid, started;
} WheelPoll;

/* Use the last completed round, never combine samples across rounds. */
int wheel_poll_ready(const WheelPoll *p, uint32_t now);

/* On CAN reopen, break odometry continuity even for a sub-100 ms outage. */
void wheel_poll_restart(WheelPoll *p);

/* Queries are 10 ms apart. Only the current slot's first matching CAN
   response can contribute. publish must enqueue or drop, never wait. */
void wheel_poll_tick(WheelPoll *p, uint32_t now,
                     int (*query)(const VehicleZdtCanFrame *),
                     void (*publish)(const uint8_t *));
void wheel_poll_response(WheelPoll *p, uint32_t now, uint32_t ext_id,
                         const uint8_t data[8], uint32_t dlc);
#endif
