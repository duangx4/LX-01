"""Stationary LX-01 table/three-seat manipulation probe. Distances in metres."""

import json
import math
from pathlib import Path

from simulation.webots.arena.material import material_collision, material_shape
from simulation.webots.mecanum.actuator_topology import ActuatorRouter, profile

PIVOT = (-0.002, -0.0845)
HOME = (-0.008910583, 0.144543387, 0.209113254)
RAIL = (0.071825748, 0.997417196)
SEATS = ((0.047837, 0.003951), (0.003951, -0.047837), (-0.003951, 0.047837))
TCP_ABOVE_CENTER = 0.028
TRAVEL_Z = 0.213
OPEN = 0.16
GARAGE_JOINTS = dict(arm_yaw=-.55677, arm_reach=-.02596, arm_lift=0.,
                     tray_yaw=-.06548, arm_grip=OPEN)


def swing_radius(home, reach):
    return math.hypot(home[0] - PIVOT[0] + reach * RAIL[0],
                      home[1] - PIVOT[1] + reach * RAIL[1])


def ik(x, y, z, home=HOME, lift_limits=(-0.12, 0.01)):
    wx, wy = home[0] - PIVOT[0], home[1] - PIVOT[1]
    dx, dy = x - PIVOT[0], y - PIVOT[1]
    ux, uy = RAIL
    projection = wx * ux + wy * uy
    reach = math.sqrt(dx * dx + dy * dy - (wx * uy - wy * ux) ** 2) - projection
    yaw = math.remainder(
        math.atan2(dy, dx) - math.atan2(wy + reach * uy, wx + reach * ux), math.tau
    )
    lift = z - home[2]
    if not (-0.12 <= reach <= 0.055 and lift_limits[0] <= lift <= lift_limits[1]):
        raise RuntimeError(
            f"Cartesian goal exceeds simulated travel: {(x, y, z)}, reach={reach}, lift={lift}"
        )
    return {"arm_reach": reach, "arm_lift": lift, "arm_yaw": yaw}


def transform(matrix, point):
    return [
        matrix[i + 3] + sum(matrix[i + j] * value for j, value in enumerate(point))
        for i in (0, 4, 8)
    ]


class Bench:
    home = HOME
    travel_z = TRAVEL_Z
    lift_limits = (-0.12, 0.01)
    arrival_samples = 1
    arrival_dwell_s = .16
    # A move ends when the encoder stays inside these bands for arrival_samples
    # consecutive steps. 0.06 mm and 1 mrad are tighter than every release
    # audit (0.5 mm lateral, 0.9 mm height), so the band is an experiment knob.
    arrival_linear_tolerance = 0.00006
    arrival_angular_tolerance = 0.001
    # Fixed pause after a jaw command or a withdrawal. Only waiting, no motion,
    # so scaling it changes no contact dynamics. 1 keeps the archived pace.
    settle_scale = 1.0
    gcs_pace = False
    tray_index_s = .300

    def __init__(self, s, out, dt, trace, router, payload):
        self.payload = payload
        self.s, self.out, self.dt, self.trace = s, out, dt, trace
        self.body = s.getSelf()
        self.material = s.getFromDef("PICK_MATERIAL")
        self.source = s.getFromDef("PICK_SOURCE")
        self.tool, self.left, self.right, self.tray = [
            self.body.getFromProtoDef(name)
            for name in ("ARM_TOOL", "JAW_LEFT", "JAW_RIGHT", "TASK_TRAY")
        ]
        self.contact_nodes = {
            "left_jaw": self.left,
            "right_jaw": self.right,
            "tray": self.tray,
            "raw_table": self.source,
        }
        self.hardware = {
            "chassis": self.body,
            "lift_frame": self.body.getFromProtoDef("ARM_LIFT_LINK"),
            "reach_frame": self.tool,
            "yaw_frame": self.body.getFromProtoDef("ARM_YAW_LINK"),
        }
        self.fingers = {"left_jaw", "right_jaw"}
        self.phase = "initialize"
        self.motors, self.sensors = {}, {}
        for name, speed in [
            ("arm_yaw", 0.48),
            ("arm_reach", 0.055),
            ("arm_lift", 0.030),
            ("arm_grip", 0.22),
            ("tray_yaw", 0.8),
        ]:
            self.motors[name] = router.bind(
                name, s.getDevice("arm_grip::left" if name == "arm_grip" else name)
            )
            if name != "arm_grip":
                self.motors[name].setVelocity(speed)
            self.sensors[name] = s.getDevice(name + "_sensor")
            self.sensors[name].enable(dt)
        self.sensors["right_follower"] = s.getDevice("arm_grip_right_sensor")
        self.sensors["right_follower"].enable(dt)
        self.jaw_sensors = {
            name: s.getDevice("jaw_" + name + "_link") for name in ("left", "right")
        }
        for sensor in self.jaw_sensors.values():
            sensor.enable(dt)
        for wheel in ("fl", "fr", "rl", "rr"):
            motor = router.bind("wheel_" + wheel, s.getDevice("wheel_" + wheel))
            motor.setPosition(float("inf"))
            motor.setVelocity(0)
        self.capture = None
        self.pending_lift = None
        self.events = []
        self.neighbor = None
        self.neighbor_start = None
        self.max_drift = 0.0
        self.expected_support = None
        self.support_seen = False
        self.neighbor_contact_count = 0
        self.neighbor_max_tilt_deg = 0
        self.camera = next(
            (
                s.getDeviceByIndex(i)
                for i in range(s.getNumberOfDevices())
                if s.getDeviceByIndex(i).getName() == "lx01_pick_camera"
            ),
            None,
        )
        self.min_neighbor_gap = None
        self.ids = set()
        self.peak_capture_error_m = 0.0
        self.peak_carry_tilt_deg = 0.0
        self.result = {
            "ok": False,
            "events": self.events,
            "seats_completed": [],
            "grip_model": "ODE contact friction between the CAD jaws and the 40 g free workpiece",
        }
        if payload:
            self.result["payload_conditions"] = payload
            self.result["loaded_cycles"] = []
        self.start = self.body.getPosition()
        self.max_base_motion = 0.0

    @staticmethod
    def body_relative(node, reference):
        p = node.getPose(reference)
        return [p[3], p[7], p[11]]

    def body_xyz(self, node):
        p = node.getPose(self.body)
        return [p[3], p[7], p[11]]

    def step(self):
        if self.s.step(self.dt) < 0:
            raise RuntimeError("simulation stopped")
        t = self.s.getTime()
        tcp = self.tool.getPosition()
        material = self.material.getPosition()
        contacts = self.material.getContactPoints()
        # Webots reports the owner of each contact, rather than its opposite body.
        # The same ODE contact has the same world coordinates on both Solids.
        coords = {tuple(round(v, 7) for v in p.point) for p in contacts}
        contact_nodes = {**self.contact_nodes, **self.hardware}
        matches = {
            name: [
                p.point
                for p in node.getContactPoints()
                if tuple(round(v, 7) for v in p.point) in coords
            ]
            for name, node in contact_nodes.items()
        }
        self.ids = {name for name, pts in matches.items() if pts}
        self.contact_locations = matches
        self.finger_contacts = {name: matches[name] for name in self.fingers}
        if self.expected_support in self.ids:
            self.support_seen = True
        if self.capture is not None:
            target = transform(self.tool.getPose(), self.capture)
            self.peak_carry_tilt_deg = max(
                self.peak_carry_tilt_deg,
                math.degrees(
                    math.acos(max(-1, min(1, self.material.getOrientation()[8])))
                ),
            )
            self.peak_capture_error_m = max(
                self.peak_capture_error_m, math.dist(target, material)
            )
        neighbor = self.neighbor.getPosition() if self.neighbor else None
        if neighbor and self.neighbor_start:
            self.max_drift = max(
                self.max_drift, math.dist(neighbor, self.neighbor_start)
            )
            self.neighbor_max_tilt_deg = max(
                self.neighbor_max_tilt_deg,
                math.degrees(
                    math.acos(max(-1, min(1, self.neighbor.getOrientation()[8])))
                ),
            )
            neighbor_points = {
                tuple(round(v, 7) for v in p.point)
                for p in self.neighbor.getContactPoints()
            }
            if neighbor_points.intersection(coords) or any(
                tuple(round(v, 7) for v in p.point) in neighbor_points
                for jaw in (self.left, self.right)
                for p in jaw.getContactPoints()
            ):
                self.neighbor_contact_count += 1
            # Bound each tilted official workpiece with a vertical cylinder. Their
            # separation is a lower bound on the 3D clearance of the true profiles.
            up = (self.material.getOrientation()[8], self.neighbor.getOrientation()[8])
            sine = [math.sqrt(max(0, 1 - c * c)) for c in up]
            xy_extent = 0.050 + 0.030 * sum(sine)
            z_extent = 0.030 * sum(abs(c) for c in up) + 0.025 * sum(sine)
            gap = math.hypot(
                max(0, math.dist(neighbor[:2], material[:2]) - xy_extent),
                max(0, abs(neighbor[2] - material[2]) - z_extent),
            )
            self.min_neighbor_gap = (
                gap
                if self.min_neighbor_gap is None
                else min(gap, self.min_neighbor_gap)
            )
        self.max_base_motion = max(
            self.max_base_motion, math.dist(self.start, self.body.getPosition())
        )
        self.trace.write(
            json.dumps(
                {
                    **self.trace_fields(),
                    "velocity": self.material.getVelocity(),
                    "t": t,
                    "phase": self.phase,
                    "tcp_world_m": tcp,
                    "material_world_m": material,
                    "material_up": [
                        self.material.getOrientation()[k] for k in (2, 5, 8)
                    ],
                    "material_contacts": sorted(self.ids),
                    "support_points_world_m": {name: points for name, points in matches.items() if points
                                               and (name in ("tray", "floor", "bench") or name.startswith("stack_base_"))},
                    "neighbor_world_m": neighbor,
                    "q": {key: s.getValue() for key, s in self.sensors.items()},
                    "jaw_forces_local_N": {
                        side: sensor.getValues()[:3]
                        for side, sensor in self.jaw_sensors.items()
                    },
                },
                allow_nan=False,
            )
            + "\n"
        )
        collision = self.ids.intersection(self.hardware)
        if collision:
            raise RuntimeError(
                f"workpiece contacted vehicle hardware in {self.phase}: {sorted(collision)}"
            )
        if self.peak_capture_error_m > 0.010 or self.peak_carry_tilt_deg > 20:
            raise RuntimeError(f"workpiece escaped the simulated hold in {self.phase}")

    def trace_fields(self):
        return {}

    def hold(self, sec):
        for _ in range(math.ceil(sec * 1000 / self.dt)):
            self.step()

    def move(self, phase, **targets):
        self.phase = phase
        if self.gcs_pace:
            from .lx01_gcs_servo import command_move
            command_move(self, targets)
        else:
            for key, v in targets.items():
                self.motors[key].setPosition(v)
        consecutive = 0
        for _ in range(math.ceil(14_000 / self.dt)):
            self.step()
            at_target = all(
                abs(self.sensors[k].getValue() - v)
                < (self.arrival_linear_tolerance if k in ("arm_lift", "arm_reach")
                   else self.arrival_angular_tolerance)
                for k, v in targets.items()
            )
            consecutive = consecutive + 1 if at_target else 0
            if consecutive >= self.arrival_samples:
                self.hold(self.arrival_dwell_s)
                return
        raise RuntimeError("timeout in " + phase)

    def xyz(self, phase, p):
        self.move(phase, **ik(*p, home=self.home, lift_limits=self.lift_limits))

    def note(self, kind, **fields):
        self.events.append(
            dict(event=kind, time_s=self.s.getTime(), phase=self.phase, **fields)
        )

    def pickup(self, label, target=None, *, merge_lift=False):
        p = target if target is not None else self.body_xyz(self.material)
        initial_height = self.body_xyz(self.material)[2]
        if merge_lift and self.pending_lift is not None:
            self.finish_lift(self.pending_lift[0])
        self.xyz(label + "_over", [*p[:2], self.travel_z])
        self.xyz(label + "_down", [*p[:2], p[2] + TCP_ABOVE_CENTER])
        self.phase = label + "_close"
        self.motors["arm_grip"].setPosition(0.0)
        for _ in range(math.ceil(2_000 / self.dt)):
            self.step()
            if self.fingers <= self.ids:
                q = self.sensors["arm_grip"].getValue()
                self.hold(0.35 * self.settle_scale)
                if not self.fingers <= self.ids:
                    raise RuntimeError("two-jaw contact did not persist during closure")
                self.capture = self.body_relative(self.material, self.tool)
                self.note(
                    "bilateral_contact",
                    jaw_force_magnitudes_N={
                        side: math.hypot(*sensor.getValues()[:3])
                        for side, sensor in self.jaw_sensors.items()
                    },
                    q_rad=q,
                    contact_points_world_m=self.finger_contacts,
                )
                break
        else:
            raise RuntimeError("no simultaneous left and right contact in " + label)
        if merge_lift:
            # Start the climb without waiting: the caller's next horizontal
            # stroke already goes to the same travel height, so the arrival
            # check is paid once instead of twice.
            self.motors["arm_lift"].setPosition(self.travel_z - self.home[2])
            self.pending_lift = (label, initial_height)
            return
        self.xyz(label + "_lift", [*p[:2], self.travel_z])
        lifted = self.body_xyz(self.material)[2] - initial_height
        self.note("lift", dz_m=lifted)
        if lifted < 0.035:
            raise RuntimeError(f"insufficient physical lift {lifted:.6f} m in {label}")

    def finish_lift(self, label, *, initial_height=None):
        """Settle the climb started by merge_lift and record the lift event."""
        if initial_height is None:
            if self.pending_lift is None or self.pending_lift[0] != label:
                raise RuntimeError(f"no pending lift for {label}")
            initial_height = self.pending_lift[1]
        self.pending_lift = None
        target = self.travel_z - self.home[2]
        for _ in range(math.ceil(3000 / self.dt)):
            self.step()
            if abs(self.sensors["arm_lift"].getValue() - target) < self.arrival_linear_tolerance:
                break
        lifted = self.body_xyz(self.material)[2] - initial_height
        self.note("lift", dz_m=lifted)
        if lifted < 0.035:
            raise RuntimeError(f"insufficient physical lift {lifted:.6f} m in {label}")

    def place(self, label, center, support, release_xy=None):
        target = center[:2] if release_xy is None else release_xy
        self.xyz(label + "_over", [*target, self.travel_z])
        self.xyz(label + "_down", [*target, center[2] + TCP_ABOVE_CENTER + 0.0002])
        self.phase = label + "_open"
        self.capture = None
        self.expected_support = "tray" if support is self.tray else "raw_table"
        self.support_seen = False
        self.move(self.phase, arm_grip=OPEN)
        self.xyz(label + "_withdraw", [*center[:2], self.travel_z])
        self.hold(0.3)
        p = self.body_xyz(self.material)
        error = math.dist(p[:2], center[:2])
        z_error = abs(p[2] - center[2])
        tilt = math.degrees(
            math.acos(max(-1, min(1, self.material.getOrientation()[8])))
        )
        supported = self.support_seen
        self.expected_support = None
        self.note(
            "release",
            site=label,
            lateral_error_m=error,
            z_error_m=z_error,
            tilt_deg=tilt,
            supported=supported,
        )
        if (
            not supported
            or error > (0.0005 if support is self.tray else 0.001)
            or z_error > 0.0009
            or tilt > 2
        ):
            raise RuntimeError(f"unstable release {label}: {self.events[-1]}")

    def seat(self, index, offset=(0.0, 0.0)):
        x, y = SEATS[index]
        return transform(self.tray.getPose(self.body), [x + offset[0], y + offset[1], 0.033])

    def exercise_loaded_seat(self, index):
        """Translate a nonrotating reference frame; the parked tray supplies real contacts."""
        p = self.payload
        center = self.seat(index)
        start = self.body_xyz(self.material)
        # Forward, lateral, diagonal. Body axes are parallel to the world in this bench.
        direction = ((0, 1), (1, 0), (2 ** -0.5, 2 ** -0.5))[index]
        nodes = [self.material] + ([self.neighbor] if self.neighbor else [])
        rows = []
        self.result["loaded_cycles"].append({"seat": index + 1, "body_axis": direction, "phases": rows})
        accel = p["chassis_acceleration_m_s2"]
        pulse = p["pulse_duration_s"]
        for phase, acceleration, duration in (
            ("accelerate", accel, pulse), ("cruise", 0, p["cruise_duration_s"]),
            ("brake", -accel, pulse), ("settle", 0, 0.30),
        ):
            self.phase = f"loaded_{index + 1}_{phase}"
            # Each free competition workpiece has mass 0.040 kg. No forces on held items.
            force = [-0.040 * acceleration * v for v in direction] + [0.0]
            peak_offset = peak_tilt = peak_drift = 0.0
            support_steps = 0
            steps = math.ceil(1000 * duration / self.dt)
            for _ in range(steps):
                if acceleration:
                    for node in nodes:
                        node.addForce(force, False)
                self.step()
                pos = self.body_xyz(self.material)
                error = math.dist(pos[:2], center[:2])
                drift = math.dist(pos[:2], start[:2])
                tilt = math.degrees(math.acos(max(-1, min(1, self.material.getOrientation()[8]))))
                peak_offset, peak_tilt = max(peak_offset, error), max(peak_tilt, tilt)
                peak_drift = max(peak_drift, drift)
                support_steps += "tray" in self.ids
            rows.append({
                "phase": phase, "a_m_s2": acceleration, "exposure_s": steps * self.dt / 1000,
                "peak_center_error_m": peak_offset, "peak_drift_m": peak_drift,
                "end_center_error_m": error, "end_z_error_m": abs(pos[2] - center[2]),
                "peak_tilt_deg": peak_tilt, "support_steps": support_steps, "steps": steps,
            })
        final = rows[-1]
        if ("tray" not in self.ids or final["end_center_error_m"] > 0.0005
                or final["end_z_error_m"] > 0.0009 or final["peak_tilt_deg"] > 2):
            raise RuntimeError(f"unstable after loaded start and stop in seat {index + 1}: {final}")

    def add_neighbor(self):
        seat_world = transform(self.tray.getPose(), [*SEATS[0], 0.03305])
        pos = " ".join(f"{v:.12g}" for v in seat_world)
        contact = 'contactMaterial "item" ' if self.payload else ""
        self.s.getRoot().getField("children").importMFNodeFromString(
            -1,
            f'DEF PICK_NEIGHBOR Solid {{ name "blue adjacent workpiece" translation {pos} {contact}children [ '
            + material_shape((0.1, 0.3, 0.95))
            + "] boundingObject "
            + material_collision()
            + " physics Physics { density -1 mass .040 } }",
        )
        self.neighbor = self.s.getFromDef("PICK_NEIGHBOR")
        self.hold(0.32)
        self.neighbor_start = self.neighbor.getPosition()
        p = self.body_xyz(self.neighbor)
        if (
            math.dist(p[:2], self.seat(0)[:2]) > 0.0005
            or abs(p[2] - self.seat(0)[2]) > 0.0009
        ):
            raise RuntimeError("adjacent fixture failed to settle in the seat")
        self.note("adjacent_fixture_loaded", seat=1, world_m=self.neighbor_start)

    def run(self):
        self.move("open", arm_grip=OPEN)
        self.move("index_empty_tray", tray_yaw=math.radians(135))
        self.hold(0.15)
        source = self.body_xyz(self.material)
        for i in range(3):
            if i == 2:
                self.add_neighbor()
            self.pickup(f"table_to_{i + 1}")
            release = self.seat(i, self.payload["drop_offset_tray_m"])[:2] if self.payload else None
            self.place(f"seat_{i + 1}", self.seat(i), self.tray, release)
            if self.payload:
                self.exercise_loaded_seat(i)
            if i == 2 and self.camera:
                self.camera.enable(16 * self.dt)
                self.hold(16 * self.dt / 1000)
                self.camera.saveImage(str(self.out / "pick_place.png"), 95)
                self.camera.disable()
            self.pickup(f"retrieve_{i + 1}", self.seat(i) if self.payload else None)
            self.place(f"returned_{i + 1}", source, self.source)
            self.result["seats_completed"].append(i + 1)
        self.result["neighbor"] = {
            "seat": 1,
            "during_cycle": 3,
            "max_drift_m": self.max_drift,
            "max_tilt_deg": self.neighbor_max_tilt_deg,
            "min_3d_envelope_gap_m": self.min_neighbor_gap,
            "contact_steps": self.neighbor_contact_count,
        }
        if (
            self.max_drift > 0.0005
            or self.neighbor_contact_count
            or self.neighbor_max_tilt_deg > 2
            or self.min_neighbor_gap <= 0
        ):
            raise RuntimeError("adjacent workpiece disturbed")
        if self.max_base_motion > 1e-6:
            raise RuntimeError("chassis moved during the stationary bench test")
        self.result["ok"] = True


def run_pick_place(supervisor, output_dir, step_ms=None, *, payload=None):
    out = Path(output_dir)
    dt = step_ms or int(supervisor.getBasicTimeStep())
    with (out / "pick_trace.jsonl").open("w", encoding="utf8") as trace:
        router = ActuatorRouter(
            profile(), supervisor.getTime, out / "pick_actuators.jsonl"
        )
        try:
            bench = Bench(supervisor, out, dt, trace, router, payload)
            try:
                bench.run()
            except RuntimeError as error:
                bench.result["reason"] = str(error)
            bench.result.update(
                actuators=router.snapshot(),
                max_base_motion_m=bench.max_base_motion,
                simulated_time_s=supervisor.getTime(),
                peak_capture_error_m=bench.peak_capture_error_m,
                peak_carry_tilt_deg=bench.peak_carry_tilt_deg,
                external_grip_assistance=False,
            )
        finally:
            router.close()
    (out / "pick_place.json").write_text(
        json.dumps(bench.result, indent=2, allow_nan=False), encoding="utf8"
    )
    return bench.result
