"""GCS motor setpoints mapped into SI units for a revised STEP simulation."""
import math
import os

POSITION_GAIN = 26.
LOADED_REACH_ACCELERATION = 1.2


def _scale(name, default):
    """Positive multiplier from the environment; 1 keeps the validated pace."""
    try:
        value = float(os.environ.get(name, default))
    except ValueError:
        return 1.
    return value if math.isfinite(value) and value > 0. else 1.


# The validated 0.284 m full-extension swing holds 1 rad/s² and 0.8 rad/s.
# Multiplying them is a simulation-only experiment: the default stays 1 so
# every archived run reproduces its recorded timing without extra variables.
LOADED_RATE_SCALE = _scale("LX01_LOADED_RATE_SCALE", "1")
LOADED_ACCEL_SCALE = _scale("LX01_LOADED_ACCEL_SCALE", "1")
# Freely seated 40 g pieces on the 48 mm tray radius are bounded to 0.6 m/s².
TRAY_LOADED_ACCELERATION = .6 * _scale("LX01_TRAY_ACCEL_SCALE", "1")


def validated_loaded_yaw_limits(radius):
    # Tangential and centripetal limits of the validated 0.284 m full-extension
    # swing: 1 rad/s² and 0.8 rad/s.
    return .8 * math.sqrt(.284 / radius), .284 / radius


def loaded_yaw_limits(radius):
    """Executed limits. Scaling them must not change which seat is chosen."""
    rate, accel = validated_loaded_yaw_limits(radius)
    return rate * LOADED_RATE_SCALE, accel * LOADED_ACCEL_SCALE


def world_motor_limits():
    # GCS yyb_move.c uses 3200 pulses/rev in its travel-time model.
    # It treats the raw acceleration byte numerically as RPM/s.
    lift_m_per_rev = 3.2 / 80.
    reach_m_per_rev = 3.2 / 25.465
    return {
        "wheelMaxRate": 250 * math.tau / 60,
        "wheelAcceleration": 150 * math.tau / 60,
        "liftMaxRate": 2000 * lift_m_per_rev / 60,
        "liftAcceleration": 8 * 240 * lift_m_per_rev / 60,
        "reachMaxRate": 1000 * reach_m_per_rev / 60,
        "reachAcceleration": 8 * 230 * reach_m_per_rev / 60,
        # Quoted servo times set the trajectory. These ceilings allow the
        # quintic command to reach its peak on the LX-01 joint stroke.
        "yawMaxRate": 12.,
        "trayMaxRate": 40.,
    }
