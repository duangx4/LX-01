#include "vehicle_drive_mix.h"

#include <limits.h>

static int32_t clamp_round(double value)
{
    if (value > (double)INT32_MAX) return INT32_MAX;
    if (value < (double)INT32_MIN) return INT32_MIN;
    return value >= 0.0 ? (int32_t)(value + .5) : (int32_t)(value - .5);
}

int vehicle_drive_mix(int32_t vx_mm_s, int32_t vy_mm_s, int32_t wz_mrad_s,
                      const VehicleDriveGeometry *geometry,
                      VehicleWheelCommand *out)
{
    double k, rotational;
    double wheel[4];
    double scale = 1.0;
    double max_abs = 0.0;
    if (geometry == 0 || out == 0 || geometry->wheel_radius_mm <= 0 ||
        geometry->wheelbase_mm <= 0 || geometry->track_mm <= 0 ||
        geometry->max_wheel_mm_s <= 0) return 0;
    k = ((double)geometry->wheelbase_mm + (double)geometry->track_mm) / 2.0;
    rotational = ((double)wz_mrad_s * k) / 1000.0;
    wheel[0] = vx_mm_s - vy_mm_s - rotational;
    wheel[1] = vx_mm_s + vy_mm_s + rotational;
    wheel[2] = vx_mm_s + vy_mm_s - rotational;
    wheel[3] = vx_mm_s - vy_mm_s + rotational;
    for (unsigned int i = 0; i < 4U; ++i)
        if (wheel[i] > max_abs || -wheel[i] > max_abs) max_abs = wheel[i] >= 0 ? wheel[i] : -wheel[i];
    if (max_abs > geometry->max_wheel_mm_s) scale = geometry->max_wheel_mm_s / max_abs;
    out->fl_mm_s = clamp_round(wheel[0] * scale);
    out->fr_mm_s = clamp_round(wheel[1] * scale);
    out->rl_mm_s = clamp_round(wheel[2] * scale);
    out->rr_mm_s = clamp_round(wheel[3] * scale);
    return 1;
}

int vehicle_drive_mix_selftest(void)
{
    VehicleDriveGeometry geometry = {40, 200, 180, 1000};
    VehicleWheelCommand out;
    if (!vehicle_drive_mix(500, 0, 0, &geometry, &out) ||
        out.fl_mm_s != 500 || out.fr_mm_s != 500 || out.rl_mm_s != 500 || out.rr_mm_s != 500)
        return 0;
    if (!vehicle_drive_mix(0, 500, 0, &geometry, &out) ||
        out.fl_mm_s != -500 || out.fr_mm_s != 500 || out.rl_mm_s != 500 || out.rr_mm_s != -500)
        return 0;
    if (!vehicle_drive_mix(0, 0, 1000, &geometry, &out) ||
        out.fl_mm_s != -190 || out.fr_mm_s != 190 || out.rl_mm_s != -190 || out.rr_mm_s != 190)
        return 0;
    return 1;
}
