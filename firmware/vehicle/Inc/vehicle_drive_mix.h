#ifndef VEHICLE_DRIVE_MIX_H
#define VEHICLE_DRIVE_MIX_H

#include <stdint.h>

typedef struct {
    int32_t wheel_radius_mm;
    int32_t wheelbase_mm;
    int32_t track_mm;
    int32_t max_wheel_mm_s;
} VehicleDriveGeometry;

typedef struct {
    int32_t fl_mm_s;
    int32_t fr_mm_s;
    int32_t rl_mm_s;
    int32_t rr_mm_s;
} VehicleWheelCommand;

/* Body command units: mm/s, mm/s, mrad/s. Output order: FL, FR, RL, RR. */
int vehicle_drive_mix(int32_t vx_mm_s, int32_t vy_mm_s, int32_t wz_mrad_s,
                      const VehicleDriveGeometry *geometry,
                      VehicleWheelCommand *out);

int vehicle_drive_mix_selftest(void);

#endif
