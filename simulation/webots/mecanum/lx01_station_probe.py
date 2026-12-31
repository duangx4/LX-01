"""Independent static placements to measure revised STEP station scan accuracy."""
import math

from .lx01_parked import parked_fix
from .lx01_station_audit import audit_step_stations
from .lx01_station_stops import scan_heading


FIXTURES = [
    ("departure", (.91, .96, 0.)), ("qr", (.91, 0., 0.)),
    ("raw", (.00891, .855457, math.pi / 2)),
    *(("roughing", (x, -.88, math.pi / 2)) for x in (-.15, 0., .15)),
    *(("staging", (-.88, y, 0.)) for y in (-.15, 0., .15)),
]
# Offset injected in odometry, plus a separate change to the physical placement.
CASES = [
    ("positive", (.025, -.018), (0., 0., 0.)),
    ("negative", (-.025, .018), (0., 0., 0.)),
    ("zero", (0., 0.), (0., 0., 0.)),
    ("displaced", (.018, .025), (.002, -.003, math.radians(.2))),
]


def run_stations(supervisor, output):
    dt = int(supervisor.getBasicTimeStep())
    body = supervisor.getSelf()
    imu = supervisor.getDevice("navigation_imu")
    imu.enable(dt)
    encoders = []
    for corner in ("fl", "fr", "rl", "rr"):
        wheel = supervisor.getDevice("wheel_" + corner)
        wheel.setPosition(math.inf)
        wheel.setVelocity(0.)
        encoder = supervisor.getDevice("encoder_" + corner)
        encoder.enable(dt)
        encoders.append(encoder)

    def tick():
        if supervisor.step(dt) < 0:
            raise RuntimeError("Webots stopped during station probe")

    rows = []
    expected = []
    for number, (station, work_pose) in enumerate(FIXTURES):
        nom_x, nom_y, work_yaw = work_pose
        if station == "roughing":
            nom_y += .030
        for case, (dx, dy), (move_x, move_y, turn) in CASES:
            x, y = nom_x + move_x, nom_y + move_y
            yaw = scan_heading(station, (nom_x, nom_y, work_yaw)) + turn
            body.getField("translation").setSFVec3f([x, y, 0.])
            body.getField("rotation").setSFRotation([0., 0., 1., yaw])
            body.resetPhysics()
            for _ in range(20):
                tick()
            label = f"{station}_{number}_{case}"
            expected.append(label)
            prior = [x + dx, y + dy, imu.getRollPitchYaw()[2]]
            row = parked_fix(supervisor, step=tick, wheel_angles=lambda: [e.getValue() for e in encoders],
                             prior=prior, station=label, output=output)
            actual = body.getPosition()
            row.update(fixture_pose=[x, y, yaw], work_pose=work_pose, station_type=station, case=case,
                       before_error_m=math.dist(prior[:2], actual[:2]),
                       after_error_m=math.dist(row["pose"][:2], actual[:2]))
            row["within_limit"] = (row["after_error_m"] < .010 and row["accepted"]
                                   and (case != "zero" or row["pose"] == row["prior"]))
            rows.append(row)
    audit = audit_step_stations(output, rows, expected)
    return dict(ok=all(r["within_limit"] for r in rows) and audit["ok"], trials=rows, scan_audit=audit)
