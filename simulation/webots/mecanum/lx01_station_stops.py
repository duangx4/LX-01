"""Station scan headings and stopped odometry updates for the STEP competition car."""
import math

from ..arena.model import load_config, param
from .lx01_parked import parked_fix


def scan_heading(station, work_pose):
    if station in ("staging", "raw"):
        return work_pose[2]
    if station not in ("departure", "qr", "roughing"):
        raise ValueError(f"unrecognised STEP stop: {station}")
    cfg = load_config(verify_rule_hash=False)
    tx = param(cfg, "raw_material_center_x_m")
    ty = param(cfg, "raw_material_center_y_m")
    yaw = math.atan2(ty-work_pose[1], tx-work_pose[0])
    # The revised chassis sees the distant rim with fewer edge returns from this angle.
    return math.remainder(yaw + (math.radians(10) if station == "roughing" else 0.), math.tau)


def step_station_stop(robot, station, work_pose):
    """Drive to the scan orientation, correct XY while stopped, retract, then face the workpiece."""
    x, y, yaw = work_pose
    # Move 30 mm toward the centre lane before yawing beside the painted roughing zone.
    scan_y = y + .030 if station == "roughing" else y
    if station == "staging":
        # At the middle ring the deployed head sweeps into obstacle 01.
        # Scan at the north ring, stow the head and then approach the assigned ring.
        scan_y = .150
    heading = scan_heading(station, (x, scan_y, yaw))
    robot.go(station + "_scan", (x, scan_y, heading))
    robot.drive.command((0., 0., 0.))
    robot.phase = station + "_lidar"
    # Verify the wheel encoders again after the waypoint stop. parked_fix
    # keeps checking through deployment, scan and retraction.
    row = parked_fix(robot.s, step=robot.step, wheel_angles=lambda: tuple(robot.drive.angles),
                     prior=robot.drive.pose, station=station, output=robot.out, wheel_check_ms=20)
    robot.station_fixes.append(row)
    if row["accepted"]:
        robot.drive.pose = tuple(row["pose"])
    if station == "roughing":
        robot.go("roughing_realign", (x, scan_y, yaw), transit=True)
    if scan_y != y or abs(math.remainder(yaw-heading, math.tau)) > .001:
        robot.go(station + "_work", work_pose, transit=(station == "departure"))
    return row
