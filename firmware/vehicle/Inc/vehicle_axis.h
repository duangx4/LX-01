#ifndef VEHICLE_AXIS_H
#define VEHICLE_AXIS_H

#include <stdint.h>

typedef enum { AXIS_LIFT = 1, AXIS_SLIDE = 2 } VehicleAxisKind;
typedef enum { AXIS_HOLD, AXIS_MOVE_NEGATIVE, AXIS_MOVE_POSITIVE } VehicleAxisOutput;
typedef enum { AXIS_IDLE, AXIS_MOVING, AXIS_SETTLING, AXIS_HOLDING, AXIS_LOCKED } VehicleAxisPhase;
typedef enum {
    AXIS_OK, AXIS_CONFIG, AXIS_NOT_HOMED, AXIS_PERMIT, AXIS_SUPPORT,
    AXIS_ESTOP, AXIS_SENSOR, AXIS_STALE, AXIS_TRAVEL, AXIS_LIMIT,
    AXIS_RANGE, AXIS_TIMEOUT, AXIS_STALLED
} VehicleAxisFault;

typedef struct {
    uint32_t sample_ms;
    int32_t position; /* Zero is the confirmed home; positive is away from home. */
    uint8_t valid, homed, near_limit, far_limit;
    uint8_t permitted, support_confirmed, estop;
} VehicleAxisInput;

typedef struct {
    VehicleAxisKind kind;
    VehicleAxisPhase phase;
    VehicleAxisFault fault;
    int32_t span, tolerance, target, last_position;
    uint32_t started_ms, progress_ms, settle_ms;
    uint8_t pending;
} VehicleAxis;

void vehicle_axis_init(VehicleAxis *axis, VehicleAxisKind kind, int32_t span, int32_t tolerance);
/* Out-of-range requests lock the controller. A valid request replaces the
   pending target but does not emit motion until a fresh tick validates input. */
int vehicle_axis_request(VehicleAxis *axis, int32_t target);
/* Cancellation is deliberate and reversible; it never clears a safety lock. */
void vehicle_axis_cancel(VehicleAxis *axis);
VehicleAxisOutput vehicle_axis_tick(VehicleAxis *axis, uint32_t now,
                                    const VehicleAxisInput *in);

#endif
