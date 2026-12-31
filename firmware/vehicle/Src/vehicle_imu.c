#include "vehicle_imu.h"
#include <string.h>

#define IMU_MAX_AGE_MS 300U
#define IMU_FRAME_MS 30U

void vehicle_imu_init(VehicleImu *imu, uint32_t now)
{
    memset(imu, 0, sizeof *imu);
    imu->boot_ms = now;
}

void vehicle_imu_invalidate(VehicleImu *imu)
{
    imu->have_yaw = imu->have_gyro = imu->stable_frames = imu->used = 0U;
}

static void expire(VehicleImu *imu, uint32_t now)
{
    if ((imu->used && now - imu->frame_ms > IMU_FRAME_MS) ||
        (imu->have_yaw && now - imu->yaw_ms > IMU_MAX_AGE_MS) ||
        (imu->have_gyro && now - imu->gyro_ms > IMU_MAX_AGE_MS))
        vehicle_imu_invalidate(imu);
}

/* One turn is 65536 counts. The input is at most one turn from zero. */
static int32_t wrap(int32_t delta)
{
    if (delta >= 32768) return delta - 65536;
    if (delta < -32768) return delta + 65536;
    return delta;
}

static void accept(VehicleImu *imu)
{
    int32_t raw = imu->frame[6] + 256 * imu->frame[7];
    if (raw >= 32768) raw -= 65536;
    if (imu->frame[1] == 0x52U) {
        imu->gyro = raw;
        imu->gyro_ms = imu->frame_ms;
        imu->have_gyro = 1U;
        if (raw < -16 || raw > 16) imu->stable_frames = 0U;
        return;
    }
    imu->yaw = raw;
    imu->yaw_ms = imu->frame_ms;
    imu->have_yaw = 1U;
    if (imu->initialized || imu->yaw_ms - imu->boot_ms < 1000U ||
        !imu->have_gyro || imu->gyro < -16 || imu->gyro > 16) return;

    /* Same 1 degree and 1 degree/s startup bounds as the standalone bench,
       rounded down to whole counts. Compare through the signed yaw seam. */
    int32_t delta = wrap(raw - imu->anchor);
    if (!imu->stable_frames || delta < -182 || delta > 182) {
        imu->anchor = raw;
        imu->stable_ms = imu->yaw_ms;
        imu->stable_frames = 1U;
    } else {
        if (imu->stable_frames < 5U) ++imu->stable_frames;
        if (imu->stable_frames >= 5U && imu->yaw_ms - imu->stable_ms >= 1000U) {
            imu->offset = raw;
            imu->initialized = 1U;
        }
    }
}

void vehicle_imu_feed(VehicleImu *imu, uint8_t byte, uint32_t arrival_ms)
{
    expire(imu, arrival_ms);
    if (!imu->used) {
        if (byte != 0x55U) {
            vehicle_imu_invalidate(imu);
            return;
        }
        imu->frame_ms = arrival_ms;
    } else if (imu->used == 1U && byte != 0x52U && byte != 0x53U) {
        vehicle_imu_invalidate(imu);
        if (byte != 0x55U) return;
        imu->frame_ms = arrival_ms;
    }
    imu->frame[imu->used++] = byte;
    if (imu->used != sizeof imu->frame) return;
    uint8_t sum = 0U;
    for (unsigned int i = 0; i < 10U; ++i) sum = (uint8_t)(sum + imu->frame[i]);
    if (sum == byte) accept(imu);
    else vehicle_imu_invalidate(imu);
    imu->used = 0U;
}

int vehicle_imu_read(VehicleImu *imu, uint32_t now, VehicleHeading *out)
{
    expire(imu, now);
    out->heading_cdeg = out->gyro_cdps = 0;
    if (!imu->initialized || !imu->have_yaw || !imu->have_gyro) return 0;
    out->heading_cdeg = wrap(imu->yaw - imu->offset) * 18000 / 32768;
    out->gyro_cdps = (int32_t)((int64_t)imu->gyro * 200000 / 32768);
    return 1;
}
