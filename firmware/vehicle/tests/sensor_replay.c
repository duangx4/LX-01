/* Native-only deterministic inputs. Nothing here opens a port or talks to HAL. */
#include "vehicle_home.h"
#include "vehicle_imu.h"
#include <assert.h>
#include <string.h>

#ifdef NDEBUG
#error Replay checks require assertions
#endif

static VehicleImu imu;
static VehicleHeading reading;

static void packet(uint32_t t, uint8_t type, int raw, int flip, uint32_t gap)
{
    uint8_t bytes[11] = {0x55, type, 0, 0, 0, 0, (uint8_t)raw, (uint8_t)((uint16_t)raw >> 8)};
    for (int i = 0; i < 10; ++i) bytes[10] = (uint8_t)(bytes[10] + bytes[i]);
    if (flip >= 0) bytes[flip / 8] ^= (uint8_t)(1U << (flip % 8));
    for (uint32_t i = 0; i < 11; ++i)
        vehicle_imu_feed(&imu, bytes[i], t + i + (i >= 5 ? gap : 0U));
}

static void pair(uint32_t t, int gyro, int yaw)
{
    packet(t, 0x52, gyro, -1, 0);
    packet(t + 12U, 0x53, yaw, -1, 0);
}

static void unavailable(uint32_t t)
{
    assert(!vehicle_imu_read(&imu, t, &reading));
    assert(reading.heading_cdeg == 0 && reading.gyro_cdps == 0);
}

static void stable(uint32_t origin)
{
    vehicle_imu_init(&imu, origin);
    for (uint32_t t = 0; t < 2000; t += 100) {
        pair(origin + t, 0, 32586);
        unavailable(origin + t + 22);
    }
    pair(origin + 2000, 0, 32586);
    assert(vehicle_imu_read(&imu, origin + 2022, &reading));
    assert(reading.heading_cdeg == 0);
}

static void imu_startup(void)
{
    vehicle_imu_init(&imu, 0);
    for (uint32_t t = 0; t <= 2200; t += 100) pair(t, 17, 0);
    unavailable(2222);
    for (uint32_t t = 2300; t <= 3500; t += 100) pair(t, 0, t % 200 ? 183 : 0);
    unavailable(3522);
    for (uint32_t t = 3600; t <= 4900; t += 100) packet(t, 0x53, 0, -1, 0);
    unavailable(4910);
    /* Stationary across the signed endpoint, including a wrapped clock. */
    uint32_t origin = UINT32_MAX - 1500U;
    vehicle_imu_init(&imu, origin);
    for (uint32_t t = 0; t <= 2000; t += 100) pair(origin + t, -16, t % 200 ? -32760 : 32760);
    assert(vehicle_imu_read(&imu, origin + 2022, &reading));
    assert(reading.gyro_cdps == -97 && reading.heading_cdeg == 0);
}

static void imu_age(void)
{
    uint32_t origin = UINT32_MAX - 2200U;
    stable(origin);
    assert(vehicle_imu_read(&imu, origin + 2300, &reading));
    unavailable(origin + 2301);
    packet(origin + 2310, 0x52, 1, -1, 0);
    unavailable(origin + 2320);
    packet(origin + 2330, 0x53, -32586, -1, 0);
    assert(vehicle_imu_read(&imu, origin + 2340, &reading));
    assert(reading.heading_cdeg == 199 && reading.gyro_cdps == 6);
    packet(origin + 2500, 0x52, -32768, -1, 0);
    assert(vehicle_imu_read(&imu, origin + 2630, &reading));
    assert(reading.gyro_cdps == -200000);
    unavailable(origin + 2631);
    /* Bytes drained late retain the timestamp of the first byte, not read time. */
    pair(origin + 2700, 0, 0);
    unavailable(origin + 3001);
}

static void imu_damage(void)
{
    for (int type = 0x52; type <= 0x53; ++type) {
        for (int bit = 0; bit < 88; ++bit) {
            stable(0);
            packet(2100, (uint8_t)type, 123, bit, 0);
            unavailable(2110);
            pair(2200, 0, 32586);
            assert(vehicle_imu_read(&imu, 2222, &reading));
        }
    }
    stable(0);
    packet(2100, 0x53, 0, -1, 21);
    unavailable(2131);
    pair(2200, 0, 32586);
    vehicle_imu_invalidate(&imu);
    packet(2300, 0x53, 0, -1, 0);
    unavailable(2310);
    pair(2400, 0, 32586);
    assert(vehicle_imu_read(&imu, 2422, &reading));
}

static VehicleHome home;
static HomeInput sample;

static void init(HomeAxis axis, uint32_t t, int32_t position)
{
    vehicle_home_init(&home, axis, 100, 8);
    sample = (HomeInput){.sample_ms = t, .position = position, .valid = 1, .permitted = 1,
                         .support_confirmed = (uint8_t)(axis == HOME_LIFT)};
    assert(vehicle_home_tick(&home, t, &sample, 0) == HOME_HOLD);
}

static HomeOutput tick(uint32_t dt, int start)
{
    sample.sample_ms += dt;
    return vehicle_home_tick(&home, sample.sample_ms, &sample, start);
}

static void locked(HomeFault fault)
{
    assert(home.phase == HOME_LOCKED && home.fault == fault);
    sample = (HomeInput){.valid = 1, .permitted = 1, .support_confirmed = 1};
    assert(tick(10, 0) == HOME_HOLD && tick(10, 1) == HOME_HOLD);
    assert(home.phase == HOME_LOCKED && home.fault == fault);
}

static void virtual_axis(HomeAxis axis, int distance)
{
    /* Zero is deliberately not encoder zero. A virtual switch has two
       counts of release hysteresis. Only requests from the C guard move it. */
    init(axis, UINT32_MAX - 45U, -23 + distance);
    sample.near_limit = (uint8_t)(distance == 0);
    assert(tick(0, 0) == HOME_HOLD && home.phase == HOME_IDLE);
    HomeOutput output = tick(10, 1);
    int backoff = 0, creep = 0;
    for (int i = 0; i < 80 && home.phase != HOME_READY; ++i) {
        if (output == HOME_SEEK) sample.position -= 2;
        if (output == HOME_BACKOFF) { ++sample.position; ++backoff; }
        if (output == HOME_CREEP) { --sample.position; ++creep; }
        if (sample.position == -23) sample.near_limit = 1;
        if (sample.position >= -21) sample.near_limit = 0;
        output = tick(10, 0);
        if (home.phase == HOME_CONTACT || home.phase == HOME_CLEAR || home.phase == HOME_VERIFYING)
            assert(output == HOME_HOLD);
        assert(home.phase != HOME_LOCKED && sample.position >= -23);
    }
    assert(backoff == 2 && creep == 2 && output == HOME_HOLD);
    assert(home.phase == HOME_READY && home.zero == -23);
    assert(tick(10, 1) == HOME_HOLD && home.phase == HOME_READY);
}

static void home_cycle(void)
{
    virtual_axis(HOME_LIFT, 20);
    virtual_axis(HOME_SLIDE, 0);
    vehicle_home_init(&home, HOME_SLIDE, 100, 0);
    locked(HOME_CONFIG);
    vehicle_home_init(&home, HOME_LIFT, 100, 8);
    assert(tick(10, 0) == HOME_HOLD && home.phase == HOME_IDLE);
}

static void home_limits(void)
{
    init(HOME_LIFT, 0, 10);
    sample.valid = 0;
    assert(tick(0, 1) == HOME_HOLD);
    locked(HOME_SENSOR);
    init(HOME_SLIDE, 0, 10);
    sample.near_limit = sample.far_limit = 1;
    assert(tick(0, 1) == HOME_HOLD);
    locked(HOME_SENSOR);
    init(HOME_LIFT, 0, 10);
    assert(tick(0, 1) == HOME_SEEK);
    sample.far_limit = 1;
    assert(tick(1, 0) == HOME_HOLD);
    locked(HOME_FAR_LIMIT);
    init(HOME_LIFT, 0, 10);
    sample.near_limit = 1;
    assert(tick(0, 1) == HOME_HOLD);
    sample.near_limit = 0;
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_UNSTABLE);
}

static void home_freshness(void)
{
    init(HOME_LIFT, UINT32_MAX - 20U, 10);
    assert(tick(0, 1) == HOME_SEEK);
    assert(vehicle_home_tick(&home, 9, &sample, 0) == HOME_SEEK);
    assert(vehicle_home_tick(&home, 10, &sample, 0) == HOME_HOLD);
    locked(HOME_STALE);
    init(HOME_LIFT, 10, 0);
    sample.near_limit = 1;
    assert(tick(0, 1) == HOME_HOLD);
    assert(vehicle_home_tick(&home, 30, &sample, 0) == HOME_HOLD);
    assert(tick(20, 0) == HOME_BACKOFF);
    sample.near_limit = 0;
    ++sample.position;
    assert(tick(10, 0) == HOME_HOLD);
    assert(vehicle_home_tick(&home, 60, &sample, 0) == HOME_HOLD);
    assert(tick(20, 0) == HOME_CREEP);
    assert(tick(31, 0) == HOME_HOLD);
    locked(HOME_STALE);
    init(HOME_SLIDE, 100, 10);
    assert(tick(0, 1) == HOME_SEEK);
    sample.sample_ms = 99;
    assert(vehicle_home_tick(&home, 101, &sample, 0) == HOME_HOLD);
    locked(HOME_STALE);
}

static void home_motion(void)
{
    init(HOME_LIFT, 0, 10);
    assert(tick(0, 1) == HOME_SEEK);
    for (int i = 1; i < 15; ++i) assert(tick(10, 0) == HOME_SEEK);
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_STALLED);
    init(HOME_SLIDE, 0, 10);
    assert(tick(0, 1) == HOME_SEEK);
    ++sample.position;
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_DIRECTION);
    init(HOME_LIFT, 0, INT32_MAX);
    assert(tick(0, 1) == HOME_SEEK);
    sample.position = INT32_MIN;
    sample.near_limit = 1;
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_TRAVEL);
    init(HOME_SLIDE, 0, 0);
    sample.near_limit = 1;
    assert(tick(0, 1) == HOME_HOLD && tick(20, 0) == HOME_BACKOFF);
    sample.position = 8;
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_TRAVEL);
}

static void home_timeout(void)
{
    init(HOME_SLIDE, UINT32_MAX - 2300U, 100);
    assert(tick(0, 1) == HOME_SEEK);
    for (int i = 1; i < 400; ++i) {
        if (!(i % 10)) --sample.position;
        assert(tick(10, 1) == HOME_SEEK);
    }
    assert(tick(10, 1) == HOME_HOLD);
    locked(HOME_TIMEOUT);
}

static void home_reset(void)
{
    init(HOME_LIFT, 0, 10);
    assert(tick(10, 1) == HOME_SEEK);
    sample.estop = 1;
    assert(tick(10, 1) == HOME_HOLD && home.phase == HOME_LOCKED);
    sample.estop = 0;
    vehicle_home_init(&home, HOME_LIFT, 100, 8);
    assert(tick(10, 1) == HOME_HOLD && home.phase == HOME_IDLE);
    assert(tick(10, 1) == HOME_HOLD && home.phase == HOME_IDLE);
    assert(tick(10, 0) == HOME_HOLD);
    assert(tick(10, 1) == HOME_SEEK);
}

static void home_missed_return(void)
{
    init(HOME_LIFT, 0, 11);
    assert(tick(10, 1) == HOME_SEEK);
    sample.near_limit = 1;
    sample.position = 10;
    assert(tick(10, 0) == HOME_HOLD && tick(20, 0) == HOME_BACKOFF);
    sample.near_limit = 0;
    sample.position = 12;
    assert(tick(10, 0) == HOME_HOLD && tick(20, 0) == HOME_CREEP);
    sample.position = 11;
    assert(tick(10, 0) == HOME_CREEP);
    sample.position = 10;
    assert(tick(10, 0) == HOME_HOLD);
    locked(HOME_TRAVEL);
}

static void home_protection(void)
{
    init(HOME_LIFT, 0, 10);
    sample.support_confirmed = 0;
    assert(tick(0, 1) == HOME_HOLD);
    locked(HOME_SUPPORT);
    init(HOME_LIFT, 0, 10);
    assert(tick(0, 1) == HOME_SEEK);
    sample.support_confirmed = 0;
    assert(tick(1, 0) == HOME_HOLD);
    locked(HOME_SUPPORT);
    virtual_axis(HOME_LIFT, 0);
    --sample.position;
    assert(tick(1, 0) == HOME_HOLD);
    locked(HOME_UNSTABLE);
    init(HOME_SLIDE, 0, 0);
    assert(tick(0, 1) == HOME_SEEK);
    sample.permitted = 0;
    assert(tick(1, 0) == HOME_HOLD);
    locked(HOME_PERMIT);
    init(HOME_LIFT, 0, 0);
    assert(tick(0, 1) == HOME_SEEK);
    sample.estop = 1;
    assert(tick(1, 0) == HOME_HOLD);
    locked(HOME_ESTOP);
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
#define RUN(name) if (!strcmp(argv[1], #name)) { name(); return 0; }
    RUN(imu_startup)
    RUN(imu_age)
    RUN(imu_damage)
    RUN(home_cycle)
    RUN(home_limits)
    RUN(home_freshness)
    RUN(home_motion)
    RUN(home_timeout)
    RUN(home_reset)
    RUN(home_missed_return)
    RUN(home_protection)
    return 1;
}
