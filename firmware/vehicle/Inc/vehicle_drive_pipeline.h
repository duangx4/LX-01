#ifndef VEHICLE_DRIVE_PIPELINE_H
#define VEHICLE_DRIVE_PIPELINE_H

#include "vehicle_motion_safety.h"
#include "vehicle_drive_mix.h"
#include "vehicle_zdt_adapter.h"
#include "vehicle_zdt_frame.h"

typedef struct {
    VehicleDriveGeometry geometry;
    VehicleZdtConfig zdt;
} VehicleDriveConfig;

extern const VehicleDriveConfig vehicle_bench_drive_config;

int vehicle_drive_pipeline_build(const BridgeWireMotion *body,
                                 const VehicleDriveConfig *config,
                                 VehicleZdtCanFrame out[4]);

/* 1: fresh command frames. 0: inactive command, four stops are ready.
 * -1: invalid arguments or frame construction failed; do not use out. */
int vehicle_drive_pipeline_update(VehicleMotionSafety *safety, uint32_t now_ms,
                                  const VehicleDriveConfig *config,
                                  VehicleZdtCanFrame out[4]);

int vehicle_drive_pipeline_selftest(void);

#endif
