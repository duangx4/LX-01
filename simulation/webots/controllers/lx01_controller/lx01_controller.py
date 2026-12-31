"""Bounded LX-01 CAD device demonstration in Webots R2025a."""
import json
import math
import os
import statistics
import sys
import traceback
from collections import Counter
from datetime import datetime
from pathlib import Path

from controller import Supervisor

ROOT = Path(os.environ.get("WEBOTS_ARENA_PROJECT_ROOT", Path(__file__).resolve().parents[4]))
sys.path.insert(0, str(ROOT))
from simulation.webots.mecanum.actuator_topology import ActuatorRouter, audit_capture, profile
from simulation.webots.mecanum.core import forward, integrate
from simulation.webots.mecanum.race_conditions import GroundResponse, ground_wheel_deltas
from simulation.webots.mecanum.lidar_model import profile as lidar_profile

WHEELS = ("fl", "fr", "rl", "rr")
CAD = {"wheel_radius_m": .03813459, "wheelbase_m": .203, "track_m": .2214}
TARGET = {"arm_yaw": .18, "arm_lift": -.025, "arm_reach": -.025,
          "arm_grip": .10, "tray_yaw": math.pi / 2}
# These transforms are measured relative to the immediate moving parent.
LINKS = {"arm_yaw": ("ARM_YAW_LINK", None), "arm_lift": ("ARM_LIFT_LINK", "ARM_YAW_LINK"),
         "arm_reach": ("ARM_TOOL", "ARM_LIFT_LINK"), "arm_grip": ("JAW_LEFT", "ARM_TOOL"),
         "right_follower": ("JAW_RIGHT", "ARM_TOOL"), "tray_yaw": ("TASK_TRAY", None)}
LIDAR = lidar_profile("stl19p")


def write_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def angle_delta(a, b):
    # Angular distance between the rotations of two row-major 4x4 poses.
    dot = sum(a[i] * b[i] for i in (0, 1, 2, 4, 5, 6, 8, 9, 10))
    return math.acos(max(-1., min(1., (dot - 1.) / 2.)))


def offset_delta(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in (3, 7, 11)))


class Demonstration:
    def __init__(self, supervisor, output, router, trace, conditions=None):
        self.s, self.output, self.trace = supervisor, output, trace
        self.dt = int(supervisor.getBasicTimeStep())
        self.period = LIDAR["sample_period_ms"]
        self.body = supervisor.getSelf()
        self.translation = self.body.getField("translation")
        self.rotation = self.body.getField("rotation")
        self.start = list(self.translation.getSFVec3f())
        orientation = self.body.getOrientation()
        self.pose = (self.start[0], self.start[1], math.atan2(orientation[3], orientation[0]))
        self.home_pose = self.pose
        self.encoder_pose = self.pose
        self.conditions = conditions
        self.ground = GroundResponse(conditions)
        self.motors = {name: router.bind(name, supervisor.getDevice(
            "arm_grip::left" if name == "arm_grip" else name)) for name in TARGET}
        self.wheels = [router.bind("wheel_" + name, supervisor.getDevice("wheel_" + name))
                       for name in WHEELS]
        self.encoders = [supervisor.getDevice("encoder_" + name) for name in WHEELS]
        self.sensors = {name: supervisor.getDevice(name + "_sensor") for name in TARGET}
        self.sensors["right_follower"] = supervisor.getDevice("arm_grip_right_sensor")
        for sensor in [*self.encoders, *self.sensors.values()]:
            sensor.enable(self.dt)
        for wheel in self.wheels:
            wheel.setPosition(math.inf)
            wheel.setVelocity(0.)
        devices = [supervisor.getDeviceByIndex(i) for i in range(supervisor.getNumberOfDevices())]
        by_name = {device.getName(): device for device in devices}
        self.camera = by_name.get("lx01_inspection_camera")
        self.material_camera = by_name.get("lx01_material_camera")
        self.fixture = supervisor.getFromDef("LX01_REFERENCE_PLATE") is not None
        self.images = {}
        self.lidar = supervisor.getDevice("navigation_lidar")
        self.lidar_node = self.body.getFromProtoDef("LIDAR_SENSOR")
        casing = self.body.getFromProtoDef("LIDAR_CASING")
        casing.setVisibility(self.lidar_node, False)
        self.lidar.enable(self.period)
        self.lidar.enablePointCloud()
        self.links = {name: (self.body.getFromProtoDef(link),
                             self.body.getFromProtoDef(parent) if parent else self.body)
                      for name, (link, parent) in LINKS.items()}
        self.rotors = [self.body.getFromProtoDef("ROTOR_" + name.upper()) for name in WHEELS]
        self.angles = None
        self.phase = "initial"
        self.steps = 0

    def advance(self):
        if self.s.step(self.dt) < 0:
            raise RuntimeError("Webots stopped before the demonstration finished")
        self.steps += 1
        wheels = [sensor.getValue() for sensor in self.encoders]
        joints = {name: sensor.getValue() for name, sensor in self.sensors.items()}
        if not all(math.isfinite(v) for v in [*wheels, *joints.values()]):
            raise RuntimeError("Non-finite Webots position feedback")
        if self.angles is not None:
            increments = [a - b for a, b in zip(wheels, self.angles)]
            if max(increments) - min(increments) > .002:
                raise RuntimeError("Unequal wheel increments in the straight-only demonstration")
            self.encoder_pose = integrate(self.encoder_pose, forward(increments, CAD))
            effective_turns = ground_wheel_deltas(increments, self.conditions)
            delta = self.ground.advance(forward(effective_turns, CAD), self.pose[1], self.dt / 1000.)
            self.pose = integrate(self.pose, delta)
            if math.dist(self.home_pose[:2], self.pose[:2]) > .1:
                raise RuntimeError("Exceeded the 100 mm demonstration area")
            self.translation.setSFVec3f([*self.pose[:2], self.start[2]])
            self.rotation.setSFRotation([0., 0., 1., self.pose[2]])
        self.angles = wheels
        row = {"time_s": self.s.getTime(), "phase": self.phase, "wheel_rad": wheels,
               "joints": joints, "body_pose_world": self.pose, "encoder_pose_world": self.encoder_pose}
        self.trace.write(json.dumps(row, allow_nan=False) + "\n")
        return row

    def hold(self, seconds):
        for _ in range(math.ceil(seconds * 1000 / self.dt)):
            row = self.advance()
        return row

    def move(self, phase, targets):
        self.phase = phase
        for name, value in targets.items():
            self.motors[name].setPosition(value)
        for _ in range(math.ceil(12_000 / self.dt)):
            state = self.advance()
            if all(abs(state["joints"][name] - value) < (.0004 if name in ("arm_lift", "arm_reach") else .006)
                   for name, value in targets.items()):
                return self.hold(.2)
        raise RuntimeError(f"Joint targets timed out in {phase}: {state['joints']}")

    def link_poses(self):
        return {name: list(link.getPose(parent)) for name, (link, parent) in self.links.items()}

    def screenshot(self, name, camera):
        if camera is None:
            return
        path = self.output / (name + ".png")
        camera.enable(self.dt)
        self.hold(2*self.dt / 1000)
        try:
            width, height = camera.getWidth(), camera.getHeight()
            pixels = camera.getImage()
            if not pixels or len(pixels) != 4*width*height:
                raise RuntimeError("No BGRA image from the inspection camera")
            method = "Camera.saveImage"
            if camera.saveImage(str(path), 100) != 0 or not path.is_file():
                # Some Windows Webots builds cannot encode to the controller run path.
                from PIL import Image
                Image.frombytes("RGBA", (width,height), pixels, "raw", "BGRA").convert("RGB").save(path)
                method = "Camera.getImage (BGRA)"
            if path.read_bytes()[:8] != bytes.fromhex("89504e470d0a1a0a"):
                raise RuntimeError("Expected PNG from the inspection camera")
            luma = (0.0722 * sum(pixels[0::4]) + 0.7152 * sum(pixels[1::4]) + 0.2126 * sum(pixels[2::4]))
            self.images[name] = {"file": path.name, "width": width, "height": height, "method": method,
                                 "mean_luma_0_255": round(luma / (width * height), 3)}
        finally:
            camera.disable()

    def scan(self, label, periods=2):
        self.hold(periods * self.period / 1000)
        ranges = list(self.lidar.getRangeImage())
        points = self.lidar.getPointCloud()
        if len(ranges) != len(points) or not ranges:
            raise RuntimeError("Empty or inconsistent Webots lidar buffers")
        sensor_pose = list(self.lidar_node.getPose(self.body))
        cloud, classes, panel_distances, panel_x_ranges = [], [], [], []
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        for distance, point in zip(ranges, points):
            coords = [point.x, point.y, point.z]
            xyz = coords if all(math.isfinite(a) for a in coords) else None
            cloud.append(xyz)
            if math.isinf(distance) and distance > 0:
                state = "no_hit"
            elif not math.isfinite(distance) or distance <= 0:
                state = "invalid"
            elif distance < LIDAR["min_range_m"]:
                state = "below_min"
            else:
                state = "valid"
            classes.append(state)
            if state != "valid" or xyz is None:
                continue
            bx, by, bz = [sum(sensor_pose[row*4+j] * xyz[j] for j in range(3)) +
                          sensor_pose[row*4+3] for row in range(3)]
            wx = self.pose[0] + c*bx - s*by
            wy = self.pose[1] + s*bx + c*by
            if abs(wx-.70) < .018 and abs(wy) < .15 and 0 < bz < .16:
                panel_distances.append(bx - sensor_pose[3])
                # Compare the vertical plate along its world X normal even if slip caused yaw.
                panel_x_ranges.append(c * (bx - sensor_pose[3]) - s * (by - sensor_pose[7]))
        summary = {"time_s": self.s.getTime(), "classes": dict(Counter(classes)), "count": len(ranges),
                   "board_hits": len(panel_distances),
                   "board_forward_m": statistics.median(panel_distances) if panel_distances else None,
                   "board_normal_range_m": statistics.median(panel_x_ranges) if panel_x_ranges else None,
                   "sensor_world_x_m": self.lidar_node.getPosition()[0],
                   "sensor_pose_body_4x4": sensor_pose}
        write_json(self.output / ("lidar_" + label + ".json"), {
            **summary, "time_s": self.s.getTime(), "body_pose_world": self.pose,
            "ranges_m": [v if math.isfinite(v) else None for v in ranges],
            "classification": classes, "points_sensor_m": cloud,
            "sample_period_ms": self.lidar.getSamplingPeriod(),
            "horizontal_resolution": self.lidar.getHorizontalResolution(),
            "horizontal_fov_rad": self.lidar.getFov(), "min_valid_range_m": LIDAR["min_range_m"],
            "order": "Webots getRangeImage / getPointCloud beam index"})
        return summary

    def deployment_probe(self):
        from simulation.webots.mecanum import lidar_mount

        motor = self.s.getDevice(lidar_mount.MOTOR)
        feedback = self.s.getDevice(lidar_mount.SENSOR)
        feedback.enable(self.dt)
        zero = self.hold(.32)
        base_start = self.body.getPosition()
        events = []
        scans = {}
        max_joint_error = max_origin_error = max_yaw_error = 0.
        max_base_motion = max_wheel_motion = 0.
        for label, target in (("stowed", 0.), ("deployed", lidar_mount.DEFAULT_DEPLOY_RAD), ("restowed", 0.)):
            self.phase = label
            started = self.s.getTime()
            motor.setPosition(target)
            stable = 0
            for _ in range(math.ceil(3000 / self.dt)):
                state = self.advance()
                angle = feedback.getValue()
                if not math.isfinite(angle):
                    raise RuntimeError("Non-finite lidar joint feedback")
                stable = stable + 1 if abs(angle-target) <= .002 else 0
                max_base_motion = max(max_base_motion, math.dist(base_start, self.body.getPosition()))
                max_wheel_motion = max(max_wheel_motion, *(abs(a-b) for a,b in zip(zero["wheel_rad"], state["wheel_rad"])))
                if stable >= 3:
                    break
            else:
                raise RuntimeError("Lidar deployment did not settle at " + label)
            settled = self.s.getTime()
            captures = []
            for index in range(3 if label == "deployed" else 1):
                scan = self.scan(f"{label}_{index+1}", periods=1)
                angle = feedback.getValue()
                x, y, z, yaw = lidar_mount.extrinsics(angle)
                actual = scan["sensor_pose_body_4x4"]
                max_origin_error = max(max_origin_error, math.dist((x,y,z), (actual[3],actual[7],actual[11])))
                max_yaw_error = max(max_yaw_error, abs(math.remainder(math.atan2(actual[4],actual[0]) - yaw, 2 * math.pi)))
                max_joint_error = max(max_joint_error, abs(angle-target))
                captures.append(scan)
            scans[label] = captures
            events.append({"phase": label, "command_time_s": started, "settled_time_s": settled,
                           "target_rad": target, "feedback_rad": angle})
        stowed, deployed = scans["stowed"][0], scans["deployed"][0]
        measured_shift = deployed["sensor_world_x_m"] - stowed["sensor_world_x_m"]
        panel_shift = stowed["board_normal_range_m"] - deployed["board_normal_range_m"]
        return {"mode": "deploy_probe", "events": events, "scans": scans,
                "max_origin_residual_m": max_origin_error, "max_yaw_residual_rad": max_yaw_error,
                "max_base_motion_m": max_base_motion, "max_wheel_motion_rad": max_wheel_motion,
                "sensor_shift_x_m": measured_shift, "reference_range_reduction_m": panel_shift,
                "checks": {"joint_feedback": max_joint_error <= .002,
                           "sensor_extrinsics": max_origin_error <= .00025 and max_yaw_error <= .002,
                           "stationary": max_base_motion < 1e-6 and max_wheel_motion < 1e-6,
                           "settled_scans": all(s["count"] == 480 and s["board_hits"] > 0
                                                for captures in scans.values() for s in captures),
                           "independent_panel_motion": measured_shift > .060 and abs(panel_shift-measured_shift)<.003}}

    def run(self):
        first = self.hold(.32)
        initial_links = self.link_poses()
        initial_wheels = [list(n.getPose(self.body)) for n in self.rotors]
        before = self.scan("initial")
        self.screenshot("initial", self.camera)
        self.screenshot("materials", self.material_camera)
        self.phase = "drive_forward"
        for wheel in self.wheels:
            wheel.setVelocity(1.65)
        at_brake = self.hold(1.28)
        for wheel in self.wheels:
            wheel.setVelocity(0.)
        self.phase = "park"
        stopped = self.hold(.32)
        after = self.scan("driven")
        driven_wheels = [list(n.getPose(self.body)) for n in self.rotors]
        assembly = self.move("articulate_and_index_plus_90", TARGET)
        actuated_links = self.link_poses()
        self.screenshot("actuated", self.camera)
        second_slot = self.move("index_minus_90", {"tray_yaw": -math.pi/2})
        home = self.move("return_to_export_pose", {name: 0. for name in TARGET})
        wheel_travel = [b-a for a, b in zip(first["wheel_rad"], stopped["wheel_rad"])]
        wheel_mesh_turn = [angle_delta(a,b) for a,b in zip(initial_wheels,driven_wheels)]
        link_motion = {name: {"m": offset_delta(initial_links[name], pose),
                              "rad": angle_delta(initial_links[name], pose)}
                       for name, pose in actuated_links.items()}
        actual_end = self.body.getPosition()
        moved = math.dist(actual_end[:2], self.home_pose[:2])
        raw_distance = math.dist(self.encoder_pose[:2], self.home_pose[:2])
        ground_travel = ground_wheel_deltas(wheel_travel, self.conditions)
        predicted_pose = integrate(self.home_pose, forward(ground_travel, CAD))
        if self.ground.drive:
            predicted_pose = self.pose
        source = before["sensor_pose_body_4x4"]
        expected_source = (.125350, .000509, .040313)
        pose_error = math.dist([source[i] for i in (3,7,11)], expected_source)
        board_offset = None
        board_normal_approach = None
        sensor_travel_x = after["sensor_world_x_m"] - before["sensor_world_x_m"]
        if before["board_hits"] and after["board_hits"]:
            board_offset = before["board_forward_m"] - after["board_forward_m"]
            board_normal_approach = before["board_normal_range_m"] - after["board_normal_range_m"]
        checks = {
            "four_wheel_encoders": min(wheel_travel) > 1. and max(wheel_travel)-min(wheel_travel) < .01,
            "wheel_meshes_rotate": all(.95 < turn < math.pi for turn in wheel_mesh_turn),
            "straight_encoder_drive": .060 < raw_distance < .095 and math.dist(predicted_pose[:2], actual_end[:2]) < .0001,
            "stopped": max(abs(a-b) for a,b in zip(stopped["wheel_rad"],home["wheel_rad"])) < .001,
            "arm_yaw_link": abs(link_motion["arm_yaw"]["rad"] - abs(TARGET["arm_yaw"])) < .015,
            "lift_carriage": abs(link_motion["arm_lift"]["m"] - abs(TARGET["arm_lift"])) < .001,
            "reach_carriage": abs(link_motion["arm_reach"]["m"] - abs(TARGET["arm_reach"])) < .001,
            "jaws_move": all(abs(link_motion[k]["rad"] - abs(TARGET["arm_grip"])) < .015
                             for k in ("arm_grip", "right_follower")),
            "opposing_jaw_sensors": abs(assembly["joints"]["right_follower"] + assembly["joints"]["arm_grip"]) < .01,
            "tray_three_seats": all(abs(state["joints"]["tray_yaw"] - angle) < .008
                                    for state,angle in ((assembly,math.pi/2),(second_slot,-math.pi/2),(home,0.))),
            "tray_geometry_rotates": abs(link_motion["tray_yaw"]["rad"]-math.pi/2) < .015,
            "return_to_zero": all(abs(v) < .007 for v in home["joints"].values()),
            "lidar_mount": pose_error < .0002 and abs(math.atan2(source[4], source[0])-math.pi/2) < .003,
            "lidar_360": before["count"] == after["count"] == 480 and abs(self.lidar.getFov()-2*math.pi) < .001,
            "near_blind_hits": all(scan["classes"].get("below_min",0)>0 for scan in (before,after)),
        }
        if self.ground.drive:
            checks["ground_stopped"] = self.ground.report()["final_ground_speed_m_s"] < .001
        if self.fixture:
            checks["external_reference"] = (min(before["board_hits"],after["board_hits"]) >= 8
                                            and board_normal_approach is not None
                                            and abs(board_normal_approach - sensor_travel_x) < .014)
        if self.camera is not None:
            checks["inspection_frames"] = {"initial", "actuated"} <= self.images.keys()
        if self.material_camera is not None:
            checks["material_frame"] = "materials" in self.images
        return {"checks": checks, "inspection_camera": {"present": self.camera is not None,
                    "images": {key: value for key,value in self.images.items() if key != "materials"}},
                "material_camera": {"present": self.material_camera is not None, "image": self.images.get("materials")},
                "reference_plate_present": self.fixture, "steps": self.steps, "duration_s": self.s.getTime(),
                "drive_model": ("encoder SE(2) odometry and per-wheel effective travel in the kinematic plant"
                                if self.conditions else "four wheel joint encoders, ideal SE(2); straight command only"),
                "race_conditions": self.conditions,
                "ground_response": self.ground.report(),
                "body_travel_after_brake_command_m": math.dist(at_brake["body_pose_world"][:2], actual_end[:2]),
                "encoder_displacement_m": raw_distance, "ground_wheel_travel_rad": ground_travel,
                "encoder_position_error_m": math.dist(self.encoder_pose[:2], actual_end[:2]),
                "encoder_yaw_error_rad": math.remainder(self.encoder_pose[2] - self.pose[2], 2 * math.pi),
                "board_normal_approach_m": board_normal_approach, "lidar_origin_travel_x_m": sensor_travel_x,
                "wheel_travel_rad": wheel_travel, "wheel_mesh_turn_rad": wheel_mesh_turn,
                "traveled_m": moved, "final_xyz_m": list(actual_end), "joint_geometry_change": link_motion,
                "states": [first, stopped, assembly, second_slot, home],
                "scans": {"initial": before,"driven": after},
                "board_approach_m": board_offset, "lidar_mount_error_m": pose_error}



    def coverage_probe(self):
        """Apply the single-scan forward decision to the four simulation motors."""
        from simulation.webots.mecanum.lx01_scan import compare
        self.phase = "observe_for_forward_request"
        self.scan("initial")
        frame = json.loads((self.output / "lidar_initial.json").read_text(encoding="utf-8"))
        record = ROOT / "tests/records/2026-12-04-LX01-STEP/测量数据.json"
        comparison = compare(frame, json.loads(record.read_text(encoding="utf-8")))
        decision = comparison["single_scan_sweep_queries"]["forward"]
        write_json(self.output / "cad_scan_audit.json", comparison)
        requested_at = self.s.getTime()
        requested = .12
        allowed = decision["allowed"]
        initial_angles = list(self.angles)
        initial_position = list(self.body.getPosition())
        initial_joints = {name: sensor.getValue() for name,sensor in self.sensors.items()}
        applied = requested / CAD["wheel_radius_m"] if allowed else 0.
        self.phase = "forward_allowed_one_step" if allowed else "hold_zero_unobserved_sweep"
        for wheel in self.wheels:
            wheel.setVelocity(applied)
        self.advance()
        for wheel in self.wheels:
            wheel.setVelocity(0.)
        self.phase = "stop_and_verify"
        stopped = self.hold(.256)
        final = self.hold(.192)
        final_position = list(self.body.getPosition())
        travel = math.dist(initial_position,final_position)
        wheel_deltas = [b-a for a,b in zip(initial_angles,final["wheel_rad"])]
        encoders_still = max(abs(d) for d in wheel_deltas) < 1e-5
        motion_consistent = (.0001 < travel < .01 and min(wheel_deltas) > 0.) if allowed else (
            travel < 1e-6 and encoders_still)
        stationary_end = max(abs(a-b) for a,b in zip(stopped["wheel_rad"],final["wheel_rad"])) < 1e-5
        blocked_stationary = not allowed and motion_consistent and stationary_end
        return {"mode": "coverage_probe", "decision": decision, "requested_body_velocity_m_s": [requested,0.,0.],
                "applied_wheel_velocity_rad_s": [applied]*4, "initial_xyz_m": initial_position,
                "final_xyz_m": final_position, "wheel_delta_rad": wheel_deltas,
                "traveled_m": travel, "steps": self.steps, "duration_s": self.s.getTime(),
                "blocked_motion_verified": blocked_stationary,
                "outcome": "allowed_one_step_then_stopped" if allowed else "blocked",
                "checks": {"scan_accepted": comparison["scan_accepted_by_coverage"],
                           "fresh_scan_at_request": abs(frame["time_s"]-requested_at) < 1e-7,
                           "motion_matches_guard": motion_consistent,
                           "stopped": stationary_end,
                           "mechanisms_stationary": all(abs(final["joints"][k]-v) < 1e-5
                                                        for k,v in initial_joints.items())}}

    def manual(self):
        keyboard = self.s.getKeyboard()
        keyboard.enable(self.dt)
        # Each key press produces one target. Idle simulation steps generate no files.
        directions = {"J": ("arm_yaw", .045), "L": ("arm_yaw", -.045),
                      "I": ("arm_lift", .005), "K": ("arm_lift", -.005),
                      "U": ("arm_reach", .005), "H": ("arm_reach", -.005)}
        seats = {"1": 0., "2": math.pi/2, "3": -math.pi/2}
        targets = {name: 0. for name in TARGET}
        help_lines = ("J/L yaw   I/K lift   U/H reach",
                      "O/C gripper   1/2/3 tray slots   0 home")
        for i, msg in enumerate(help_lines):
            self.s.setLabel(i, msg, .015, .025 + i*.050, .038, 0xffffff, .02, "Arial")
        print("Focus the Webots 3D view: " + " | ".join(help_lines), flush=True)
        router = ActuatorRouter(profile(), self.s.getTime, self.output / "manual_actuators.jsonl")
        try:
            devices = {name: self.s.getDevice("arm_grip::left" if name == "arm_grip" else name)
                       for name in TARGET}
            motors = {name: router.bind(name, device) for name, device in devices.items()}
            bounds = {name: (device.getMinPosition(), device.getMaxPosition())
                      for name, device in devices.items()}
            previous = set()
            while self.s.step(self.dt) >= 0:
                pressed = set()
                code = keyboard.getKey()
                while code >= 0:
                    if 0 <= code < 128:
                        pressed.add(chr(code).upper())
                    code = keyboard.getKey()
                for key in sorted(pressed - previous):
                    if key in directions:
                        name, increment = directions[key]
                        lo, hi = bounds[name]
                        changes = {name: min(hi, max(lo, targets[name] + increment))}
                    elif key in seats:
                        changes = {"tray_yaw": seats[key]}
                    elif key in ("O", "C"):
                        changes = {"arm_grip": TARGET["arm_grip"] if key == "O" else 0.}
                    elif key == "0":
                        changes = {name: 0. for name in TARGET}
                    else:
                        continue
                    for name, value in changes.items():
                        if abs(value - targets[name]) > 1e-9:
                            motors[name].setPosition(value)
                            targets[name] = value
                    router.stream.flush()
                previous = pressed
        finally:
            router.close()


def main():
    supervisor = Supervisor()
    batch = os.environ.get("LX01_BATCH") == "1"
    coverage = os.environ.get("LX01_COVERAGE_PROBE") == "1"
    deployment = os.environ.get("LX01_DEPLOY_PROBE") == "1"
    run_dir = os.environ.get("LX01_RUN_DIR")
    folder = Path(run_dir) if run_dir else ROOT / "logs" / "webots-lx01" / datetime.now().strftime("gui-%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True, exist_ok=True)
    parked_check = os.environ.get("LX01_PARKED_CHECK") == "1"
    if os.environ.get("LX01_MOBILE_CYCLE") == "1" or parked_check:
        try:
            if parked_check:
                from simulation.webots.mecanum.lx01_parked import run_check
                result = run_check(supervisor, folder)
            else:
                from simulation.webots.mecanum.lx01_mobile import run_mobile_cycle
                result = run_mobile_cycle(supervisor, folder)
        except Exception:
            result = {"ok": False, "error": traceback.format_exc()}
        result.update(mode="parked_check" if parked_check else "mobile_cycle", status="passed" if result["ok"] else "failed")
        write_json(folder / "result.json", result)
        supervisor.simulationQuit(0 if result["ok"] else 1)
        return
    if os.environ.get("LX01_PICK_PLACE") == "1":
        try:
            from simulation.webots.mecanum.lx01_pick import run_pick_place
            payload = json.loads(os.environ.get("LX01_PAYLOAD_CONDITIONS", "null"))
            result = run_pick_place(supervisor, folder, payload=payload)
            result["status"] = "passed" if result["ok"] else "failed"
        except Exception:
            result = {"status": "failed", "error": traceback.format_exc()}
        result["mode"] = "pick_place"
        write_json(folder / "result.json", result)
        supervisor.simulationQuit(0 if result.get("status") == "passed" else 1)
        return
    router = ActuatorRouter(profile(), supervisor.getTime, folder / "actuators.jsonl")
    result = {"schema": "lx01_step_devices/v1"}
    demo = None
    try:
        with (folder / "joint_trace.jsonl").open("w", encoding="utf-8") as trace:
            conditions = json.loads(os.environ.get("LX01_RACE_CONDITIONS", "null"))
            demo = Demonstration(supervisor, folder, router, trace, conditions)
            if deployment:
                result.update(demo.deployment_probe())
            else:
                result.update(demo.coverage_probe() if coverage else demo.run())
        router.close()
        audit = audit_capture(folder / "actuators.jsonl", profile(), require_all=not (coverage or deployment))
        result["actuator_routing"] = audit
        if coverage or deployment:
            result["checks"]["wheel_routes_only"] = audit["ok"] and set(audit["command_counts"]) == {
                "wheel_" + name for name in WHEELS}
        else:
            result["checks"]["all_nine_routes"] = audit["ok"]
        result["status"] = "passed" if all(result["checks"].values()) else "failed"
    except Exception:
        result.update(status="failed", error=traceback.format_exc())
        if demo:
            for wheel in demo.wheels:
                wheel.setVelocity(0.)
    finally:
        router.close()
    write_json(folder / "result.json", result)
    print(f"LX-01 STEP device demonstration {result['status']}: {folder}", flush=True)
    if batch:
        supervisor.simulationQuit(0 if result["status"] == "passed" else 1)
    elif demo and not coverage and result["status"] == "passed":
        demo.manual()
    else:
        while supervisor.step(int(supervisor.getBasicTimeStep())) != -1:
            pass


if __name__ == "__main__":
    main()
