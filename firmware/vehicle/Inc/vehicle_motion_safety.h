#ifndef VEHICLE_MOTION_SAFETY_H
#define VEHICLE_MOTION_SAFETY_H

#include "bridge_rx.h"

typedef struct {
    BridgeRx link;
    BridgeWireMotion command;
    uint32_t fault_count;
    uint8_t command_valid;
    uint8_t explicit_stop;
} VehicleMotionSafety;

void vehicle_motion_safety_init(VehicleMotionSafety *state, uint32_t watchdog_ms);

/* Returns 1 when a fresh, valid motion/stop frame updates the safe command. */
int vehicle_motion_safety_feed(VehicleMotionSafety *state, uint8_t byte,
                               uint32_t arrival_ms);

/* Returns 1 when the current command remains fresh; otherwise clears it. */
int vehicle_motion_safety_tick(VehicleMotionSafety *state, uint32_t now_ms);

const BridgeWireMotion *vehicle_motion_safety_command(const VehicleMotionSafety *state);

/* Host-independent vectors used by the diagnostic selftest command. */
int vehicle_motion_safety_selftest(void);

#endif
