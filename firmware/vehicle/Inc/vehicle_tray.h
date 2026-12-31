#ifndef VEHICLE_TRAY_H
#define VEHICLE_TRAY_H

#include <stdint.h>

typedef enum { TRAY_HOLD, TRAY_MOVE_NEGATIVE, TRAY_MOVE_POSITIVE } VehicleTrayOutput;
typedef enum { TRAY_IDLE, TRAY_MOVING, TRAY_SETTLING, TRAY_HOLDING, TRAY_LOCKED } VehicleTrayPhase;
typedef enum {
    TRAY_OK, TRAY_CONFIG, TRAY_RANGE, TRAY_PERMIT, TRAY_ESTOP, TRAY_SENSOR,
    TRAY_STALE, TRAY_INTERLOCK, TRAY_TIMEOUT, TRAY_STALLED
} VehicleTrayFault;

typedef struct {
    uint32_t sample_ms;
    int32_t position;
    uint8_t valid, permitted, estop, gripper_safe, axis_safe, chassis_stopped;
} VehicleTrayInput;

typedef struct {
    int32_t slot_position[3], tolerance, target;
    uint8_t target_slot, pending;
    uint32_t started_ms, progress_ms, settle_ms;
    int32_t last_position;
    VehicleTrayPhase phase;
    VehicleTrayFault fault;
} VehicleTray;

void vehicle_tray_init(VehicleTray *tray, const int32_t slot_position[3], int32_t tolerance);
int vehicle_tray_request(VehicleTray *tray, uint8_t slot);
void vehicle_tray_cancel(VehicleTray *tray);
VehicleTrayOutput vehicle_tray_tick(VehicleTray *tray, uint32_t now,
                                    const VehicleTrayInput *in);

#endif
