#ifndef VEHICLE_IMU_H
#define VEHICLE_IMU_H

#include <stdint.h>

/* Receive-only HWT101. All times are on the same local millisecond clock. */
typedef struct {
    uint32_t boot_ms, frame_ms, yaw_ms, gyro_ms, stable_ms;
    int32_t yaw, gyro, anchor, offset;
    uint8_t frame[11], used, have_yaw, have_gyro, stable_frames, initialized;
} VehicleImu;

typedef struct {
    int32_t heading_cdeg, gyro_cdps;
} VehicleHeading;

void vehicle_imu_init(VehicleImu *imu, uint32_t now);
void vehicle_imu_feed(VehicleImu *imu, uint8_t byte, uint32_t arrival_ms);
/* Also use on UART overflow/error. Keep the original reference across outages. */
void vehicle_imu_invalidate(VehicleImu *imu);
/* Drain timestamped bytes before reading. Zero return means no usable heading. */
int vehicle_imu_read(VehicleImu *imu, uint32_t now, VehicleHeading *out);

#endif
