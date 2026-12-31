"""Drive the articulated STEP car, acquire one free item by camera and deliver it."""
import ctypes
import math
import os
import json
from pathlib import Path
from contextlib import ExitStack
from controller.wb import wb

from .actuator_topology import ActuatorRouter, profile
from .core import forward, integrate, inverse, waypoint_command
from .lx01_station_stops import step_station_stop
from .lx01_pick import Bench, GARAGE_JOINTS, OPEN, PIVOT, RAIL, SEATS, TCP_ABOVE_CENTER
from .vision import camera_bgr, detect_blocks


GARAGE = (1.05185, 1.05, 0.)
RAW = (.00891, .975457, 0.)
STAGING = (-.88, .15, 0.)
MARK = (-1.125, .15)
CAD = dict(wheel_radius_m=.038113254, wheelbase_m=.203, track_m=.2214,
           max_linear_m_s=.25, max_yaw_rad_s=.6, max_wheel_rad_s=12.)
WHEELS = ("fl", "fr", "rl", "rr")


def _env_scale(name, *, allow_zero=False):
    """Multiplier from the environment; 1 keeps the archived pace.

    Zero is meaningful for a pause length and meaningless for a speed, so the
    caller opts in. A rejected value falls back to 1 rather than silently
    producing a different experiment than the one recorded in run_meta.
    """
    try:
        value = float(os.environ.get(name, "1"))
    except ValueError:
        return 1.
    if not math.isfinite(value):
        return 1.
    return value if value > 0. or (allow_zero and value == 0.) else 1.


def _env_count(name, default):
    """Positive integer from the environment; default keeps the archived pace."""
    try:
        value = int(float(os.environ.get(name, default)))
    except ValueError:
        return int(default)
    return value if value > 0 else int(default)


class Drive:
    """Four compliant 45 degree traction directions on a freely moving ODE base."""

    def __init__(self, bench, router):
        self.body, self.s, self.dt = bench.body, bench.s, bench.dt
        self.motors = [router.bind("wheel_" + w, self.s.getDevice("wheel_" + w)) for w in WHEELS]
        self.encoders = [self.s.getDevice("encoder_" + w) for w in WHEELS]
        self.hubs = [self.body.getFromProtoDef("ROTOR_" + w.upper()) for w in WHEELS]
        for sensor in self.encoders:
            sensor.enable(self.dt)
        self.imu = self.s.getDevice("navigation_imu")
        self.imu.enable(self.dt)
        self.pose = GARAGE
        self.angles = None
        self.rates = [0.] * 4
        self.commanded = None
        self.path_m = 0.
        self.prior_truth = None
        self.traction = [0., 0., 0.]
        self.deflection = [0.] * 4
        self.race_conditions = json.loads(os.environ.get("LX01_RACE_CONDITIONS", "null"))
        self.wheel_travel_factors = (self.race_conditions or {}).get("wheel_travel_factors", [1.] * 4)
        self.gcs_pace = bench.revised_step and os.environ.get("LX01_GCS_PACE") == "1"
        # Positioning hops use 80/100 RPM; the scale is a simulation knob.
        self.position_rpm_scale = _env_scale("LX01_POSITION_RPM_SCALE")
        self.limits = CAD
        if self.gcs_pace:
            max_wheel = 250 * math.tau / 60
            self.limits = dict(CAD, max_linear_m_s=max_wheel * CAD["wheel_radius_m"],
                               max_yaw_rad_s=1.9, max_wheel_rad_s=max_wheel)

    def tick(self):
        angles = [s.getValue() for s in self.encoders]
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        if self.angles is None:
            self.angles = angles
            return
        if max(abs(roll), abs(pitch)) > .12:
            raise RuntimeError("base tilt exceeded 0.12 rad")
        delta = [a - b for a, b in zip(angles, self.angles)]
        self.angles = angles
        self.rates = [x * 1000 / self.dt for x in delta]
        self.pose = (*integrate(self.pose, forward(delta, CAD))[:2], yaw)
        truth = self.body.getPosition()
        if self.prior_truth is not None:
            self.path_m += math.dist(truth[:2], self.prior_truth[:2])
        self.prior_truth = truth
        # Plant-only state: force at each hub depends on contact, local ground
        # velocity and measured rotor speed. No correction of the body's pose.
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy, _, _, _, wz = self.body.getVelocity()
        bx, by = c * vx + s * vy, -s * vx + c * vy
        fx = fy = torque = 0.
        for i, (rate, hub, sign) in enumerate(zip(self.rates, self.hubs, (-1, 1, 1, -1))):
            # The simplified roller envelope includes 1 mm radial compliance.
            # Contact with the hard cylinder flickers as a free rotor turns.
            if hub.getPosition()[2] > CAD["wheel_radius_m"] + .001:
                continue
            x = (.5 if i < 2 else -.5) * CAD["wheelbase_m"]
            y = (.5 if i % 2 == 0 else -.5) * CAD["track_m"]
            # Ground-side rolling speed sets the force at this hub. The encoder
            # and navigation estimate above continue to observe full shaft travel.
            rolling_speed = CAD["wheel_radius_m"] * rate * self.wheel_travel_factors[i]
            slip = rolling_speed - (bx + sign * by + (sign * x - y) * wz)
            self.deflection[i] = max(-.02, min(.02, self.deflection[i] + self.dt * slip / 1000))
            force = max(-8., min(8., 90 * slip + 320 * self.deflection[i]))
            fx += force
            fy += sign * force
            torque += (sign * x - y) * force
        self.body.addForce([fx, fy, 0], True)
        # The R2025a Python Node.addTorque calls wb_supervisor_node_add_force.
        # Use the documented C torque entry point to apply a genuine yaw moment.
        wb.wb_supervisor_node_add_torque(self.body._ref, (ctypes.c_double * 3)(0., 0., torque), 1)
        self.traction = [fx, fy, torque]

    def leg_rpm(self, target, transit):
        distance = math.dist(self.pose[:2], target[:2])
        if not transit:
            return (80 if distance < .25 else 100) * self.position_rpm_scale
        if distance >= 1.5:
            return 250
        if distance >= .9:
            return 200
        return 180 if distance >= .55 else 150

    def race_waypoint(self, target, rpm):
        dx, dy = target[0] - self.pose[0], target[1] - self.pose[1]
        yaw = self.pose[2]
        angle = math.remainder(target[2] - yaw, math.tau)
        if math.hypot(dx, dy) <= .0009 and abs(angle) <= .005:
            return (0., 0., 0.), True
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * dx + s * dy, -s * dx + c * dy
        lever = (CAD["wheelbase_m"] + CAD["track_m"]) / 2
        # Longest of the four remaining shaft rotations. A common progress
        # factor preserves the translation/heading ratio on the checked edge.
        wheel_travel = (abs(bx) + abs(by) + lever * abs(angle)) / CAD["wheel_radius_m"]
        wheel_accel = 150 * math.tau / 60  # gcs timing estimate in RPM/s
        speed = min(rpm * math.tau / 60, math.sqrt(2 * .85 * wheel_accel * wheel_travel))
        gain = min(8., speed / wheel_travel)
        return (gain * bx, gain * by, gain * angle), False

    def command(self, velocity):
        rates = inverse(*velocity, self.limits)
        if self.commanded is None or max(abs(a-b) for a, b in zip(rates, self.commanded)) > .0002:
            for motor, rate in zip(self.motors, rates):
                motor.setVelocity(rate)
            self.commanded = rates


class Mobile(Bench):
    def __init__(self, s, out, dt, trace, router, trajectory):
        super().__init__(s, out, dt, trace, router, None)
        self.revised_step = os.environ.get("LX01_REVISED_STEP") == "1"
        self.gcs_pace = self.revised_step and os.environ.get("LX01_GCS_PACE") == "1"
        self.arm_drive_goal = None
        self.lift_travel_speed = .030
        # Final support search descends at 4 mm/s before the bottom contact is
        # confirmed. Raise it only as a simulation experiment.
        self.support_probe_speed = .004 * _env_scale("LX01_SUPPORT_PROBE_SCALE")
        arrival_scale = _env_scale("LX01_ARRIVAL_TOL_SCALE")
        self.arrival_linear_tolerance = Bench.arrival_linear_tolerance * arrival_scale
        self.arrival_angular_tolerance = Bench.arrival_angular_tolerance * arrival_scale
        self.settle_scale = _env_scale("LX01_SETTLE_SCALE", allow_zero=True)
        self.merge_lift = os.environ.get("LX01_MERGE_LIFT") == "1"
        if self.gcs_pace:
            for axis in ("arm_lift", "arm_reach", "arm_yaw", "tray_yaw"):
                self.motors[axis].setVelocity(self.motors[axis].getMaxVelocity())
            self.lift_travel_speed = self.motors["arm_lift"].getMaxVelocity()
            # The jaw keeps whatever the world sets, so an unset scale must not
            # write a value here: pinning it to 0.22 changed the archived pace
            # and every run in the batch failed on the seat guard.
            grip_scale = os.environ.get("LX01_GRIP_VELOCITY_SCALE")
            if grip_scale:
                jaw = self.motors["arm_grip"]
                jaw.setVelocity(min(.22 * _env_scale("LX01_GRIP_VELOCITY_SCALE"),
                                    jaw.getMaxVelocity()))
            self.result["gcs_pace"] = True
        self.competition_cycle = os.environ.get("LX01_BATCHES") == "2"
        self.wrist_offset = (0., .075, .125)
        if self.revised_step:
            self.arrival_samples = 3
            self.arrival_samples = _env_count("LX01_ARRIVAL_SAMPLES", self.arrival_samples)
            self.arrival_dwell_s = 0.
            manifest_path = Path(__file__).resolve().parents[1] / "protos/meshes/lx01_rev2/mesh_manifest.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf8"))
            self.home = tuple(manifest["home_tcp_body_m"])
            self.lift_limits = tuple(manifest["lift_limits_m"])
            lift = s.getDevice("arm_lift")
            if (lift.getMinPosition(), lift.getMaxPosition()) != self.lift_limits:
                raise RuntimeError("loaded lift limits disagree with the revised STEP manifest")
            self.travel_z = .190
            self.wrist_offset = (-.000217433, .074999831, .140001373)
        self.drive = Drive(self, router)
        if self.drive.race_conditions:
            self.result["race_conditions"] = self.drive.race_conditions
        self.radar_sensor = s.getDevice("lidar_deploy_sensor")
        self.radar_sensor.enable(dt)
        self.wrist = s.getDevice("lx01_wrist")
        self.floor = s.getFromDef("ARENA_FLOOR")
        self.contact_nodes["floor"] = self.floor
        self.bench = s.getFromDef("OFFLOAD_BENCH")
        if self.bench:
            self.contact_nodes["bench"] = self.bench
        self.loaded = False
        self.load_drift = 0.
        self.released_on = None
        self.free_support_steps = self.longest_free_support = 0
        self.station_fixes = []
        self.trajectory = trajectory
        self.ticks = 0
        self.trajectory.write("t_s,phase,x_m,y_m,z_m,odom_x_m,odom_y_m,imu_yaw_rad,item_x_m,item_y_m,item_z_m,truth_yaw,fx,fy,tau_z,w_fl,w_fr,w_rl,w_rr,omega_z\n")
        self.result.update(landmark_fixes=self.station_fixes, drive_model="4 ODE hub forces from measured wheel speed and 45-degree roller directions")

    def trace_fields(self):
        radar = self.radar_sensor.getValue()
        return {"cad_pose": {"position": self.body.getPosition(), "orientation": self.body.getOrientation(),
                             "wheels": [s.getValue() for s in self.drive.encoders],
                             "radar": radar if math.isfinite(radar) else None},
                "material_code": self.material_code, "material_id": getattr(self, "material_id", self.material_code)}

    material_code = 1

    def step(self):
        super().step()
        self.drive.tick()
        if self.arm_drive_goal is not None:
            waypoint, rpm = self.arm_drive_goal
            velocity, _ = self.drive.race_waypoint(waypoint, rpm)
            self.drive.command(velocity)
        if self.released_on:
            clear = not self.fingers.intersection(self.ids) and self.released_on in self.ids
            self.free_support_steps = self.free_support_steps + 1 if clear else 0
            self.longest_free_support = max(self.longest_free_support, self.free_support_steps)
        self.ticks += 1
        if self.ticks % 16 == 0:
            xyz = self.body.getPosition()
            rot = self.body.getOrientation()
            row = [self.s.getTime(), self.phase, *xyz, *self.drive.pose, *self.material.getPosition(),
                   math.atan2(rot[3], rot[0]), *self.drive.traction, *self.drive.rates, self.body.getVelocity()[5]]
            self.trajectory.write(",".join(map(str, row)) + "\n")
        if self.loaded:
            seat = self.seat(0)
            offset = math.dist(self.body_xyz(self.material), seat)
            self.load_drift = max(self.load_drift, offset)
            if offset > .004:
                raise RuntimeError(f"loose item left tray seat ({offset:.5f} m)")

    def wait_at_waypoint(self, transit):
        if not (self.revised_step and (transit or self.drive.gcs_pace)):
            self.hold(.35)
            return
        yaw = self.drive.pose[2]
        quiet_ms = 0
        for _ in range(math.ceil(350 / self.dt)):
            self.step()
            next_yaw = self.drive.pose[2]
            yaw_rate = math.remainder(next_yaw - yaw, math.tau) * 1000 / self.dt
            yaw = next_yaw
            still = abs(yaw_rate) <= .005 and all(abs(rate) <= .015 for rate in self.drive.rates)
            quiet_ms = quiet_ms + self.dt if still else 0
            if quiet_ms >= 32:
                return

    def next_ring(self, name, waypoint, *, over_seated_piece=False):
        if self.gcs_pace:
            if self.capture is not None or self.home[2] + self.sensors["arm_lift"].getValue() < self.travel_z - .001:
                raise RuntimeError("ring transfer requires an empty raised wrist")
            if over_seated_piece and self.revised_step:
                # The empty wrist has already retracted above the checked tray seat.
                # Keep that pose on the lateral move to the next ring.
                self.go(name, waypoint)
                return
            self.arm_drive_goal = waypoint, self.drive.leg_rpm(waypoint, False)
            start = self.s.getTime()
            try:
                self.move(name, arm_yaw=0., arm_reach=-.03, arm_lift=0.)
            finally:
                self.arm_drive_goal = None
                self.drive.command((0., 0., 0.))
            self.note("wrist_clear_during_drive", duration_s=self.s.getTime()-start)
        self.go(name, waypoint)

    def go(self, name, waypoint, *, transit=False):
        self.phase = name
        rpm = self.drive.leg_rpm(waypoint, transit) if self.drive.gcs_pace else None
        for _ in range(40_000 // self.dt):
            if rpm is not None:
                velocity, arrived = self.drive.race_waypoint(waypoint, rpm)
            else:
                velocity, arrived = waypoint_command(self.drive.pose, waypoint, position_tolerance=.0009,
                                                  yaw_tolerance=.005, linear_limit=.20, gain=2.5)
            self.drive.command(velocity)
            self.step()
            if arrived:
                self.wait_at_waypoint(transit)
                actual = self.body.getPosition()
                self.note("park", station=name, waypoint=waypoint, odom=self.drive.pose,
                          actual=actual, stop_error_m=math.dist(actual[:2], waypoint[:2]),
                          residual_speed_m_s=math.hypot(*self.body.getVelocity()[:2]))
                if math.dist(actual[:2], waypoint[:2]) > .030:
                    raise RuntimeError("parking error exceeded 30 mm at " + name)
                return
        raise RuntimeError(f"navigation timeout at {name}: {self.drive.pose}")

    def scan_task(self):
        from .lx01_qr import scan_task
        camera = next((self.s.getDeviceByIndex(i) for i in range(self.s.getNumberOfDevices())
                       if self.s.getDeviceByIndex(i).getName() == "lx01_task_camera"), None)
        if camera is None and os.environ.get("LX01_TASK_CAMERA") == "1":
            raise RuntimeError("required task camera is absent")
        return scan_task(self, camera) if camera is not None else None

    def observe(self, code=1):
        self.phase = "observe_raw"
        self.move(self.phase, arm_yaw=0., arm_reach=-.03, arm_lift=0.)
        self.wrist.enable(4 * self.dt)
        try:
            self.hold(.10)
            self.wrist.saveImage(str(self.out / "wrist_raw.png"), 95)
            width, height = self.wrist.getWidth(), self.wrist.getHeight()
            focal = width / (2 * math.tan(self.wrist.getFov() / 2))
            depth = self.home[2] + self.sensors["arm_lift"].getValue() + self.wrist_offset[2] - .150
            hits = detect_blocks(camera_bgr(self.wrist), code, expected_cap_radius_px=.015 * focal / depth)
            if len(hits) != 1:
                raise RuntimeError(f"expected one top of colour {code} in wrist image, found {len(hits)}")
            u, v = hits[0]["center_px"]
            reach = self.sensors["arm_reach"].getValue()
            yaw = self.sensors["arm_yaw"].getValue()
            x = self.home[0] - PIVOT[0] + reach * RAIL[0] + self.wrist_offset[0] - (v - (height - 1) / 2) * depth / focal
            y = self.home[1] - PIVOT[1] + reach * RAIL[1] + self.wrist_offset[1] - (u - (width - 1) / 2) * depth / focal
            c, s = math.cos(yaw), math.sin(yaw)
            target = (PIVOT[0] + c*x - s*y, PIVOT[1] + s*x + c*y, .120)
            self.note("camera_target", colour=code, pixel=[u, v], target_body_m=target,
                      audit_error_m=math.dist(target[:2], self.body_xyz(self.material)[:2]))
            return target
        finally:
            self.wrist.disable()

    def owned_seat(self, slot, tray_angle=None):
        # Tray origin is fixed to the base and the only moving joint is its encoder.
        if tray_angle is None:
            tray_angle = self.sensors["tray_yaw"].getValue()
        c, s = math.cos(tray_angle), math.sin(tray_angle)
        x, y = SEATS[slot]
        return (-.111694297 + c*x - s*y, s*x + c*y, .079113254 + .033)

    def offload(self, label="staging", *, mark=MARK):
        dx, dy = mark[0]-self.drive.pose[0], mark[1]-self.drive.pose[1]
        c, s = math.cos(self.drive.pose[2]), math.sin(self.drive.pose[2])
        x, y = c*dx+s*dy, -s*dx+c*dy
        support = "bench" if self.bench else "floor"
        elevation = .090 if self.bench else 0.
        self.seek_support(label, x, y, elevation + .030, support)
        self.open_supported(label + "_release", support)
        self.xyz(label + "_withdraw", (x, y, self.travel_z))
        self.hold(.40 * self.settle_scale)
        pos = self.material.getPosition()
        tilt = math.degrees(math.acos(max(-1., min(1., self.material.getOrientation()[8]))))
        error = math.dist(pos[:2], mark)
        self.note(label + "_release", target_world_m=mark, settled_world_m=pos, support=support,
                  error_m=error, tilt_deg=tilt, unsupported_by_jaws_steps=self.longest_free_support)
        if self.longest_free_support < 5 or error > .010 or abs(pos[2]-.030-elevation) > .001 or tilt > 2:
            raise RuntimeError("staging release outside 35 mm ring or unstable")
        self.released_on = None
        return x, y, elevation + .030

    def verify_retrieval(self, target):
        support = "bench" if self.bench else "floor"
        self.phase = "destination_free_hold"
        consecutive = 0
        for _ in range(math.ceil(3000 / self.dt)):
            self.step()
            settled = self.ids == {support} and abs(self.material.getPosition()[2] - target[2]) <= .001
            consecutive = consecutive + 1 if settled else 0
            if consecutive * self.dt >= 200:
                break
        else:
            raise RuntimeError("released item did not settle on the destination for 200 ms")
        # Reuse the odometry-derived mark; the material pose is sampled only for verification.
        self.pickup("destination_retrieve", target)
        self.phase = "destination_lift_hold"
        for _ in range(math.ceil(200 / self.dt)):
            self.step()
            if self.ids != self.fingers or self.material.getPosition()[2] - target[2] < .035:
                raise RuntimeError("retrieved item did not stay suspended between the jaws")
        self.offload("destination_return")

    def open_supported(self, phase, support):
        self.released_on = support
        self.free_support_steps = self.longest_free_support = 0
        self.move(phase, arm_grip=OPEN)

    def seek_support(self, label, x, y, center_z, support, *, support_ready=None):
        """Lower the held workpiece until its base contacts the requested support."""
        lower = self.s.getDevice("arm_lift").getMinPosition()
        self.xyz(label + "_over", (x, y, self.travel_z))
        if self.pending_lift is not None:
            self.finish_lift(self.pending_lift[0])
        approach = max(self.home[2] + lower + .0001, center_z + TCP_ABOVE_CENTER + .003)
        self.xyz(label + "_approach", (x, y, approach))
        self.phase = label + "_touchdown"
        self.motors["arm_lift"].setVelocity(self.support_probe_speed)
        self.motors["arm_lift"].setPosition(max(lower, center_z + TCP_ABOVE_CENTER - self.home[2] - .004))
        consecutive = 0
        for _ in range(2400 // self.dt):
            self.step()
            # Reject contact at the rim/side. Both the material and the support
            # must report the same contact at the level of the bottom collar.
            bottom = self.material.getPosition()[2] - .030
            supporting = any(abs(point[2] - bottom) <= .001 for point in self.contact_locations[support])
            ready = supporting and self.fingers <= self.ids and (support_ready is None or support_ready())
            consecutive = consecutive + 1 if ready else 0
            if consecutive >= 5:
                self.motors["arm_lift"].setPosition(self.sensors["arm_lift"].getValue())
                self.motors["arm_lift"].setVelocity(self.lift_travel_speed)
                self.note("supported_before_open", site=label, support=support,
                          consecutive_contact_steps=consecutive, contacts=sorted(self.ids), bottom_world_m=bottom)
                self.capture = None
                return
        self.motors["arm_lift"].setPosition(self.sensors["arm_lift"].getValue())
        self.hold(.20)
        support_z = self.body.getPosition()[2] + center_z - .030 if support == "tray" else center_z - .030
        self.note("release_inhibited", site=label, support=support, contacts=sorted(self.ids),
                  gripping=self.fingers <= self.ids, gap_m=self.material.getPosition()[2]-.030-support_z,
                  lift_feedback_m=self.sensors["arm_lift"].getValue(), opened=False)
        raise RuntimeError(f"{label}: no bottom support; holding material with jaws closed")

    def store(self, slot=0, release_xy=None):
        center = self.owned_seat(slot)
        name = f"tray_{slot + 1}"
        xy = center[:2] if release_xy is None else release_xy
        self.seek_support(name, *xy, center[2], "tray")
        self.open_supported(name + "_open", "tray")
        self.xyz(name + "_withdraw", (*xy, self.travel_z))
        # Count continuous jaw-free support while the wrist retracts.
        if not self.revised_step or self.free_support_steps * self.dt < 300:
            self.hold(.30 * self.settle_scale)
        pos = self.body_xyz(self.material)
        if (self.longest_free_support < 5 or math.dist(pos[:2], center[:2]) > .0005
                or abs(pos[2]-center[2]) > .0009):
            raise RuntimeError("workpiece did not remain seated after opening")
        self.note("release", site=name, supported=True, lateral_error_m=math.dist(pos[:2], center[:2]))
        self.released_on = None

    def raw_dock(self):
        self.move("garage_stow", **GARAGE_JOINTS)
        self.hold(.30)
        if self.competition_cycle:
            from .lx01_qr import EAST_CORNER
            self.go("depart_garage", EAST_CORNER, transit=True)
            step_station_stop(self, "departure", EAST_CORNER)
        self.task = self.scan_task()
        self.raw_station()

    def raw_station(self, pick_pose=RAW):
        self.go("raw_approach", (RAW[0], .96, 0.), transit=True)
        self.move("working_pose", arm_yaw=0., arm_reach=-.07, tray_yaw=math.radians(135))
        step_station_stop(self, "raw", (RAW[0], .855457, math.pi / 2))
        if pick_pose != RAW:
            self.go("turntable_rotate", (pick_pose[0], .902, pick_pose[2]), transit=True)
        self.go("raw", pick_pose)

    def run(self):
        from .lx01_task_display import display_confirmation
        self.raw_dock()
        colour = self.task["batches"][0][0] if self.task else 1
        self.pickup("raw", self.observe(colour))
        display_confirmation(self, "raw_pick", colour)
        self.store()
        self.loaded = True
        self.move("travel_stow", arm_yaw=0., arm_reach=-.07, arm_lift=0.)
        self.go("west_corner", (-.88, RAW[1], 0.))
        self.go("staging", STAGING)
        self.loaded = False
        self.pickup("tray_retrieve", self.owned_seat(0))
        target = self.offload()
        display_confirmation(self, "staging_place", colour)
        if self.revised_step:
            self.verify_retrieval(target)
        self.move("return_stow", **GARAGE_JOINTS)
        self.go("return_corner", (-.88, RAW[1], 0.))
        self.go("return_clear_turntable", (.30, .96, 0.))
        self.go("garage", GARAGE)
        self.result["ok"] = True


def run_mobile_cycle(supervisor, out):
    router = ActuatorRouter(profile(), supervisor.getTime, out / "mobile_actuators.jsonl")
    try:
        with ExitStack() as stack:
            def writer(name):
                return stack.enter_context((out / name).open("w", encoding="utf8"))
            args = (supervisor, out, int(supervisor.getBasicTimeStep()), writer("mobile_trace.jsonl"),
                    router, writer("mobile_path.csv"))
            if os.environ.get("LX01_ITEMS") == "3":
                from .lx01_cargo import Cargo
                robot = Cargo(*args, cargo=writer("cargo_trace.jsonl"))
            else:
                robot = Mobile(*args)
            try:
                robot.run()
                if getattr(robot, "task_display", None) is not None:
                    robot.task_display.capture(robot, "garage")
            except RuntimeError as error:
                robot.result["reason"] = str(error)
            finally:
                robot.drive.command((0., 0., 0.))
            robot.result.update(actuators=router.snapshot(), elapsed_s=supervisor.getTime(),
                                path_m=robot.drive.path_m, max_loaded_offset_m=robot.load_drift,
                                peak_capture_error_m=robot.peak_capture_error_m,
                                peak_carry_tilt_deg=robot.peak_carry_tilt_deg)
            return robot.result
    finally:
        router.close()
