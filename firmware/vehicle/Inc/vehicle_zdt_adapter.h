#ifndef VEHICLE_ZDT_ADAPTER_H
#define VEHICLE_ZDT_ADAPTER_H

#include "vehicle_drive_mix.h"

typedef struct {
    uint8_t node;
    uint8_t direction;
    uint16_t rpm;
} VehicleZdtWheelCommand;

typedef struct {
    int32_t wheel_radius_mm;
    uint16_t max_rpm;
    /* Both arrays follow the mixer's FL, FR, RL, RR order. */
    uint8_t forward_direction[4];
    uint8_t node[4];
} VehicleZdtConfig;

/* Convert FL/FR/RL/RR linear wheel speeds to bounded ZDT speed commands. */
int vehicle_zdt_from_wheels(const VehicleWheelCommand *wheels,
                            const VehicleZdtConfig *config,
                            VehicleZdtWheelCommand out[4]);

int vehicle_zdt_adapter_selftest(void);

#endif
