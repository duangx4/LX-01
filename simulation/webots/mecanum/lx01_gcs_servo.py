"""Reference 20 ms angular profiles applied to the measured LX-01 joint angles."""
import math

from .lx01_gcs_pace import (
    LOADED_REACH_ACCELERATION, POSITION_GAIN, TRAY_LOADED_ACCELERATION,
    loaded_yaw_limits, world_motor_limits,
)
from .lx01_pick import swing_radius


def yaw_duration_ms(angle_rad):
    """GCS PWM.c move_all uses progressively faster rates for larger swings."""
    degrees = math.degrees(abs(angle_rad))
    for limit, ms_per_13_degrees in ((28, 120), (50, 100), (100, 85), (150, 70),
                                     (250, 60), (math.inf, 50)):
        if degrees <= limit:
            return degrees * ms_per_13_degrees / 13


def command_move(bench, targets):
    # The first sensor exposure becomes available after one physics step.
    if bench.s.getTime() == 0:
        bench.step()
    profiles = {}
    limits = world_motor_limits()
    for name, target in targets.items():
        motor = bench.motors[name]
        if name == "arm_grip":
            motor.setPosition(target)
            continue
        start = bench.sensors[name].getValue()
        if not math.isfinite(start):
            raise RuntimeError(f"missing {name} encoder before servo move")
        delta = target - start
        linear = name in ("arm_lift", "arm_reach")
        if abs(delta) < (.00006 if linear else .001):
            motor.setPosition(target)
            continue
        if linear:
            axis = "lift" if name == "arm_lift" else "reach"
            accel = .8 * limits[axis + "Acceleration"]
            if bench.capture is not None:
                accel = min(accel, 1.0 if axis == "lift" else LOADED_REACH_ACCELERATION)
            # For a quintic step, peak normalized speed is 1.875 and peak
            # acceleration is 10/sqrt(3). Leave the physical servo braking room.
            duration = 1000 * max(1.875 * abs(delta) / limits[axis + "MaxRate"],
                                  math.sqrt(10/math.sqrt(3) * abs(delta) / accel))
        elif name == "arm_yaw":
            duration = yaw_duration_ms(delta) / 1.4
            if bench.capture is not None:
                reach = bench.sensors["arm_reach"].getValue()
                reach = max(reach, targets.get("arm_reach", reach))
                rate, accel = loaded_yaw_limits(swing_radius(bench.home, reach))
                duration = max(duration, 1000*1.875*abs(delta)/rate,
                               1000*math.sqrt(10/math.sqrt(3)*abs(delta)/accel))
        else:
            duration = bench.tray_index_s * 1000
            if any(item is not None for item in getattr(bench, "slots", ())):
                # LX-01 carries freely seated 40 g pieces on a 48 mm radius.
                # Bound each tangential/centripetal acceleration to 0.6 m/s².
                accel = TRAY_LOADED_ACCELERATION
                duration = max(duration, 1000*math.sqrt(10/math.sqrt(3)*abs(delta)*.048/accel),
                               1000*1.875*abs(delta)*math.sqrt(.048/accel))
        profiles[name] = (start, delta, duration)

    if bench.capture is not None and len(profiles) > 1:
        duration = max(profile[2] for profile in profiles.values())
        profiles = {name: (start, delta, duration) for name, (start, delta, _) in profiles.items()}

    elapsed = 0
    sample = 20
    while profiles:
        bench.step()
        elapsed += bench.dt
        if elapsed < sample:
            continue
        for name, (start, delta, duration) in list(profiles.items()):
            if sample >= duration:
                bench.motors[name].setPosition(targets[name])
                del profiles[name]
            else:
                u = sample / duration
                fraction = u**3 * (10 - 15*u + 6*u**2)
                # Compensate the position loop's lag and bound the reference
                # to the stroke. Leave margin for braking at the endpoint.
                slope_per_ms = 30 * u**2 * (1-u)**2 / duration
                command_fraction = min(1., fraction + (650 / POSITION_GAIN) * slope_per_ms)
                bench.motors[name].setPosition(start + delta*command_fraction)
        sample += 20
