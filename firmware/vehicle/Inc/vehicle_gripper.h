#ifndef VEHICLE_GRIPPER_H
#define VEHICLE_GRIPPER_H

#include <stdint.h>

typedef enum { GRIPPER_OPEN = 1, GRIPPER_CLOSE = 2 } VehicleGripperTarget;
typedef enum { GRIPPER_HOLD, GRIPPER_DRIVE_OPEN, GRIPPER_DRIVE_CLOSE } VehicleGripperOutput;
typedef enum { GRIPPER_IDLE, GRIPPER_MOVING, GRIPPER_SETTLING, GRIPPER_HOLDING, GRIPPER_LOCKED } VehicleGripperPhase;
typedef enum {
    GRIPPER_OK, GRIPPER_CONFIG, GRIPPER_PERMIT, GRIPPER_ESTOP, GRIPPER_SENSOR,
    GRIPPER_STALE, GRIPPER_TIMEOUT, GRIPPER_STALLED, GRIPPER_INTERLOCK,
    GRIPPER_GRASP_MISSING
} VehicleGripperFault;

typedef struct {
    uint32_t sample_ms;
    int32_t position;
    uint8_t valid, permitted, estop, tray_safe;
    uint8_t object_confirmed;
} VehicleGripperInput;

typedef struct {
    int32_t open_position, close_position, tolerance, target;
    uint32_t started_ms, progress_ms, settle_ms;
    VehicleGripperTarget target_kind;
    VehicleGripperPhase phase;
    VehicleGripperFault fault;
    int32_t last_position;
    uint8_t pending, require_object;
} VehicleGripper;

void vehicle_gripper_init(VehicleGripper *gripper, int32_t open_position,
                          int32_t close_position, int32_t tolerance);
int vehicle_gripper_request(VehicleGripper *gripper, VehicleGripperTarget target,
                            int require_object);
void vehicle_gripper_cancel(VehicleGripper *gripper);
VehicleGripperOutput vehicle_gripper_tick(VehicleGripper *gripper, uint32_t now,
                                          const VehicleGripperInput *in);

#endif
