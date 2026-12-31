"""Body-frame mecanum kinematics and waypoint tracking in SI units."""
import math


def inverse(vx, vy, wz, p):
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        raise ValueError("Non-finite velocity")
    scale = max(1., math.hypot(vx, vy)/p["max_linear_m_s"], abs(wz)/p["max_yaw_rad_s"])
    vx, vy, wz = vx/scale, vy/scale, wz/scale
    r, k = p["wheel_radius_m"], (p["wheelbase_m"]+p["track_m"])/2
    rates = [(vx-vy-k*wz)/r, (vx+vy+k*wz)/r, (vx+vy-k*wz)/r, (vx-vy+k*wz)/r]
    wheel_scale = max(1., max(abs(v) for v in rates)/p["max_wheel_rad_s"])
    return [v/wheel_scale for v in rates]

def forward(wheels, p):
    if len(wheels) != 4 or not all(math.isfinite(v) for v in wheels):
        raise ValueError("Expected four finite wheel rates or increments")
    fl, fr, rl, rr = wheels
    r, k = p["wheel_radius_m"], (p["wheelbase_m"]+p["track_m"])/2
    return (r*(fl+fr+rl+rr)/4, r*(-fl+fr+rl-rr)/4, r*(-fl+fr-rl+rr)/(4*k))

def integrate(pose, displacement):
    """Exact constant-twist SE(2) integration; input is displacement, not velocity."""
    x, y, yaw = pose
    dx, dy, da = displacement
    if abs(da) < 1e-10:
        a, b = 1., da/2
    else:
        a, b = math.sin(da)/da, (1-math.cos(da))/da
    bx, by = a*dx-b*dy, b*dx+a*dy
    return (x+math.cos(yaw)*bx-math.sin(yaw)*by, y+math.sin(yaw)*bx+math.cos(yaw)*by, yaw+da)


def waypoint_command(pose, target, *, position_tolerance=.005, yaw_tolerance=.01,
                     linear_limit=.12, yaw_limit=.5, gain=1.5):
    """Body-frame proportional command from a world-frame waypoint.

    Callers supply the estimated pose and enforce clearance along the route.
    Returns (vx, vy, wz), reached; arrival requires position AND heading.
    """
    if len(pose) != 3 or len(target) != 3 or not all(math.isfinite(v) for v in (*pose, *target)):
        raise ValueError("Expected finite SE(2) poses")
    if not all(math.isfinite(v) and v>0 for v in (position_tolerance,yaw_tolerance,linear_limit,yaw_limit,gain)):
        raise ValueError('Expected positive finite waypoint tolerances')
    dx, dy = target[0]-pose[0], target[1]-pose[1]
    yaw_error = math.atan2(math.sin(target[2]-pose[2]), math.cos(target[2]-pose[2]))
    if math.hypot(dx, dy) <= position_tolerance and abs(yaw_error) <= yaw_tolerance:
        return (0., 0., 0.), True
    # Use one progress scale for all three pose coordinates. This makes a
    # combined translation/turn follow the same swept straight SE(2) edge the
    # planner checked, rather than letting translation and yaw finish at
    # different times.
    scale = max(1., math.hypot(dx, dy)*gain/linear_limit, abs(yaw_error)*gain/yaw_limit)
    wx, wy = gain*dx/scale, gain*dy/scale
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (c*wx+s*wy, -s*wx+c*wy, gain*yaw_error/scale), False
