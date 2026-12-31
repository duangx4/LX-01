"""Run the articulated LX-01 STEP vehicle with the installed Webots R2025a."""
import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import uuid

from simulation.webots.bridge.job_manager import BridgeConfig
from .lx01_scan import audit_run
from .race_conditions import STEP_EFFECTS, apply_lighting, make_conditions, make_step_conditions

PROJECT = Path(__file__).resolve().parents[3]
WEBOTS = PROJECT / "simulation/webots"
WORLD = WEBOTS / "worlds/lx01.wbt"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--parked-check", action="store_true", help="Inject two odometry offsets at the STEP raw dock and verify parked lidar correction")
    modes.add_argument("--mobile-cycle", action="store_true", help="Drive the CAD assembly through a vision-guided contact transfer")
    parser.add_argument("--task-code", help="Render a four-group QR and read it at the east station before pickup")
    parser.add_argument("--blank-task-board", action="store_true", help="Blank the QR to test a failed camera read")
    parser.add_argument("--revised-step", action="store_true", help="Use the revised production car and re-grasp the delivered item")
    parser.add_argument("--gcs-pace", action="store_true", default=os.environ.get("LX01_GCS_PACE") == "1",
                        help="Try GCS reference drive and manipulator timing on the revised mobile STEP car")
    parser.add_argument("--bench-destination", action="store_true", help="Use a 90 mm high test support at the destination of a mobile cycle")
    parser.add_argument("--items", type=int, choices=(1, 3), default=1, help="Number of free materials in a mobile cycle")
    parser.add_argument("--batches", type=int, choices=(1, 2), default=1, help="Run both QR batches through roughing and stacking")
    parser.add_argument("--scene-seed", type=int, help="Randomize the source workpiece position in a mobile cycle")
    modes.add_argument("--coverage-probe", action="store_true", help="Request a forward step through the single-lidar coverage guard")
    modes.add_argument("--deploy-probe", action="store_true", help="Deploy the eccentric STEP lidar mount on a parked chassis and compare scans before and after")
    modes.add_argument("--pick-place", action="store_true", help="Park at the raw station and transfer a rule material through the three CAD tray seats")
    modes.add_argument("--gui", action="store_true", help="Leave the Webots window open after the demonstration")
    parser.add_argument("--timeout", type=float, help="Wall-clock limit for a bounded run in seconds")
    parser.add_argument("--race-seed", type=int, help="Reproduce wheel slip and lighting in the driving demo or mobile cycle")
    parser.add_argument("--race-effects", choices=(*STEP_EFFECTS, "drive", "brake", "lateral"),
                        help="Enable selected disturbances for a race seed (default: both)")
    parser.add_argument("--payload-seed", type=int, help="Seed seat friction, release offset and a loaded start/brake cycle in --pick-place")
    args = parser.parse_args(argv)
    if args.task_code is not None:
        from raspberry_pi.task_plan import competition_task
        if not args.mobile_cycle:
            parser.error("--task-code requires --mobile-cycle")
        try:
            competition_task(args.task_code)
        except ValueError as exc:
            parser.error(str(exc))
    if args.gcs_pace and not (args.revised_step and args.mobile_cycle):
        parser.error("--gcs-pace requires --revised-step and --mobile-cycle")
    if args.revised_step and not (args.mobile_cycle or args.parked_check):
        parser.error("--revised-step requires --mobile-cycle or --parked-check")
    if args.blank_task_board and args.task_code is None:
        parser.error("--blank-task-board requires --task-code")
    if args.items != 1 and not args.mobile_cycle:
        parser.error("--items requires --mobile-cycle")
    if args.batches == 2 and (args.items != 3 or not args.revised_step or not args.task_code or args.bench_destination):
        parser.error("two batches require --items 3, --revised-step, a four-group --task-code and the competition floor")
    if args.bench_destination and not args.mobile_cycle:
        parser.error("--bench-destination requires --mobile-cycle")
    if args.scene_seed is not None and not args.mobile_cycle:
        parser.error("--scene-seed requires --mobile-cycle")
    if args.payload_seed is not None and not args.pick_place:
        parser.error("--payload-seed requires --pick-place")
    if args.race_effects is not None and args.race_seed is None:
        parser.error("--race-effects requires --race-seed")
    conditions = None
    if args.race_seed is not None:
        effects = args.race_effects or "both"
        if args.pick_place or args.coverage_probe or args.deploy_probe or args.parked_check:
            parser.error("--race-seed requires a driving demo or mobile cycle")
        if args.mobile_cycle:
            if effects not in STEP_EFFECTS:
                parser.error("--mobile-cycle supports " + ", ".join(STEP_EFFECTS))
            conditions = make_step_conditions(args.race_seed, effects)
        else:
            if effects in ("uniform-slip", "side-bias"):
                parser.error(f"--race-effects {effects} requires --mobile-cycle")
            conditions = make_conditions(args.race_seed, effects)
    timeout_limit = 3600 if args.batches == 2 else 600
    if args.timeout is None:
        args.timeout = timeout_limit if args.mobile_cycle else 300 if args.pick_place else 150
    if not math.isfinite(args.timeout) or not 1 <= args.timeout <= timeout_limit:
        parser.error(f"--timeout must be between 1 and {timeout_limit} seconds")
    runtime = BridgeConfig.discover(project_root=os.environ.get("LX01_DEPENDENCY_REPO") or PROJECT)
    run_id = datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:8]
    # Webots' controller process can write the shared project's log root even
    # on installations where the controller cannot write into a Git worktree.
    folder = runtime.project_root / "logs/webots-lx01" / run_id
    folder.mkdir(parents=True)
    world = WORLD
    payload = None
    if args.parked_check:
        from .lx01_parked import prepare_check
        world = prepare_check(WEBOTS, folder, revised_step=args.revised_step)
    elif args.mobile_cycle:
        from .lx01_pick_scene import prepare_mobile_world
        world = prepare_mobile_world(WEBOTS, folder, args.scene_seed if args.scene_seed is not None else 42,
                                     bench_destination=args.bench_destination, task_code=args.task_code,
                                     blank_task_board=args.blank_task_board, revised_step=args.revised_step,
                                     items=args.items, batches=args.batches, gcs_pace=args.gcs_pace)
        if conditions and conditions["lighting"]:
            world.write_text(apply_lighting(world.read_text(encoding="utf8"), conditions),
                             encoding="utf8", newline="\n")
    elif args.pick_place:
        from .lx01_pick_scene import payload_conditions, prepare_pick_world
        if args.payload_seed is not None:
            payload = payload_conditions(args.payload_seed)
        world = prepare_pick_world(WEBOTS, folder, payload)
    elif args.deploy_probe:
        from .lx01_pick_scene import prepare_world_files
        world, source = prepare_world_files(WEBOTS, folder, "lx01_deploy.wbt")
        world.write_text(source.replace("DEF LX01 Lx01 {", "DEF LX01 Lx01 {\n  deployableLidar TRUE"),
                         encoding="utf-8", newline="\n")
    elif conditions and conditions["lighting"] is not None:
        from .lx01_pick_scene import prepare_world_files
        world, source = prepare_world_files(WEBOTS, folder, "lx01_race.wbt")
        world.write_text(apply_lighting(source, conditions), encoding="utf-8", newline="\n")
    env = runtime.environment(folder, run_id)
    env.update(LX01_RUN_DIR=str(folder), LX01_BATCH="0" if args.gui else "1",
               LX01_TASK_CAMERA="1" if args.task_code is not None else "0",
               LX01_REVISED_STEP="1" if args.revised_step else "0",
               LX01_GCS_PACE="1" if args.gcs_pace else "0",
               LX01_ITEMS=str(args.items), LX01_BATCHES=str(args.batches),
               LX01_MOBILE_CYCLE="1" if args.mobile_cycle else "0",
               LX01_PARKED_CHECK="1" if args.parked_check else "0",
               LX01_RACE_CONDITIONS=json.dumps(conditions),
               LX01_PAYLOAD_CONDITIONS=json.dumps(payload),
               LX01_PICK_PLACE="1" if args.pick_place else "0",
               LX01_DEPLOY_PROBE="1" if args.deploy_probe else "0",
               LX01_COVERAGE_PROBE="1" if args.coverage_probe else "0",
               WEBOTS_ARENA_PROJECT_ROOT=str(PROJECT), PYTHONUNBUFFERED="1")
    if os.environ.get("MECANUM_PORT"):
        port = int(os.environ["MECANUM_PORT"])
    else:
        with socket.socket() as available:
            available.bind(("127.0.0.1", 0))
            port = available.getsockname()[1]
    command = [str(runtime.webots_exe), f"--port={port}", "--batch",
               "--mode=realtime" if args.gui else "--mode=fast", "--stdout", "--stderr"]
    if args.batches == 2:
        command.extend(("--no-rendering", "--minimize"))
    command.append(str(world))
    proto = WEBOTS / "protos" / ("Lx01Rev2.proto" if args.revised_step else "Lx01.proto")
    mesh_dir = WEBOTS / "protos/meshes" / ("lx01_rev2" if args.revised_step else "lx01")
    mesh_manifest = mesh_dir / "mesh_manifest.json"
    parts = json.loads(mesh_manifest.read_text(encoding="utf8"))["parts"]
    files = [WORLD, proto, mesh_manifest,
             WEBOTS / "controllers/lx01_controller/lx01_controller.py",
             *((mesh_dir / part["filename"]).resolve() for part in parts.values())]
    if args.pick_place or args.mobile_cycle:
        files.extend([world, WEBOTS / "mecanum/lx01_pick.py", WEBOTS / "mecanum/lx01_pick_scene.py",
                      WEBOTS / "arena/material.py"])
    if args.parked_check:
        files.extend([world, Path(__file__), WEBOTS / "mecanum/lx01_parked.py",
                      WEBOTS / "mecanum/station_lidar_match.py", WEBOTS / "mecanum/lidar_mount.py"])
        if args.revised_step:
            files.extend(WEBOTS / "mecanum" / name for name in
                         ("lx01_station_probe.py", "lx01_station_stops.py", "lx01_station_audit.py"))
    if args.mobile_cycle:
        files.extend([WEBOTS / "mecanum/lx01_mobile.py", WEBOTS / "mecanum/vision.py",
                      WEBOTS / "mecanum/lx01_parked.py", WEBOTS / "mecanum/lx01_station_stops.py",
                      WEBOTS / "mecanum/lx01_path_audit.py",
                      WEBOTS / "mecanum/lx01_release_audit.py",
                      PROJECT / "raspberry_pi/vision.py", PROJECT / "raspberry_pi/kinematics.py", Path(__file__)])
    if args.task_code is not None:
        files.extend([WEBOTS / "mecanum/lx01_qr.py", WEBOTS / "mecanum/manipulation_scene.py",
                      WEBOTS / "mecanum/lx01_task_display.py", PROJECT / "raspberry_pi/task_display.py",
                      folder / "textures/task.png", PROJECT / "raspberry_pi/task_plan.py"])
    if args.gcs_pace:
        files.extend([WEBOTS / "mecanum/lx01_gcs_pace.py", WEBOTS / "mecanum/lx01_gcs_servo.py"])
    if args.items == 3:
        files.extend([WEBOTS / "mecanum/lx01_cargo.py", WEBOTS / "mecanum/lx01_cargo_audit.py",
                      WEBOTS / "controllers/lx01_turntable/lx01_turntable.py"])
    if args.batches == 2:
        files.extend(WEBOTS / "mecanum" / filename for filename in
                     ("lx01_stack.py", "lx01_roughing.py", "lx01_mission_audit.py",
                      "lx01_clearance.py", "lx01_station_audit.py"))
    if args.mobile_cycle or args.parked_check:
        files.extend([PROJECT / "raspberry_pi/station_lidar_match.py", WEBOTS / "mecanum/lidar_mount.py",
                      WEBOTS / "mecanum/lidar_model.py", WEBOTS / "mecanum/perception.py",
                      WEBOTS / "arena/config/arena_config.json"])
    if conditions:
        files.extend([Path(__file__), WEBOTS / "mecanum/race_conditions.py"])
        if world != WORLD:
            files.extend([world, WEBOTS / "mecanum/lx01_pick_scene.py"])
    def source_id(path):
        if path.is_relative_to(PROJECT):
            return path.relative_to(PROJECT).as_posix()
        return "run/" + path.relative_to(folder).as_posix()

    meta = {"race_conditions": conditions, "run_id": run_id, "world": source_id(world), "pick_place": args.pick_place, "gui": args.gui,
            "port": port, "coverage_probe": args.coverage_probe, "source_sha256": {
                source_id(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in files}}
    if args.deploy_probe:
        meta["deploy_probe"] = True
        for path in (world, WEBOTS / "mecanum/lidar_mount.py", Path(__file__), WEBOTS / "mecanum/lx01_pick_scene.py"):
            meta["source_sha256"][source_id(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    if args.mobile_cycle:
        meta.update(mobile_cycle=True, items=args.items, batches=args.batches, revised_step=args.revised_step, scene_seed=args.scene_seed if args.scene_seed is not None else 42,
                    destination="raised_bench" if args.bench_destination else "competition_floor")
        meta["auto_pick"] = bool(args.revised_step and args.gcs_pace and args.items == 3
                                 and env.get("LX01_AUTO_PICK") == "1")
    if args.task_code is not None:
        meta.update(task_code_fixture=args.task_code, blank_task_board=args.blank_task_board, revised_step=args.revised_step)
    if payload is not None:
        meta["payload_conditions"] = payload
    if args.gcs_pace:
        from .lx01_gcs_pace import world_motor_limits
        meta["gcs_pace"] = dict(revision="cc7b3b4143631e442594531f17a7b563a92814de",
                                world_motor_limits=world_motor_limits())
        # Parallel sweeps differ only by these multipliers, so the run must
        # carry them: without it two runs cannot be told apart after the fact.
        scales = {name: env[name] for name in (
            "LX01_LOADED_RATE_SCALE", "LX01_LOADED_ACCEL_SCALE", "LX01_TRAY_ACCEL_SCALE",
            "LX01_SUPPORT_PROBE_SCALE", "LX01_POSITION_RPM_SCALE", "LX01_ARRIVAL_TOL_SCALE",
            "LX01_SETTLE_SCALE", "LX01_ARRIVAL_SAMPLES", "LX01_GRIP_VELOCITY_SCALE", "LX01_STATION_FRAMES", "LX01_MERGE_LIFT") if env.get(name)}
        if scales:
            meta["pace_scales"] = scales
    manifest = folder / "run_meta.json"
    if args.parked_check:
        meta.update(parked_check=True, revised_step=args.revised_step)
    def save():
        manifest.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(folder, flush=True)
    with (folder/"webots_stdout.log").open("wb") as out, (folder/"webots_stderr.log").open("wb") as err:
        process = subprocess.Popen(command, cwd=PROJECT, env=env, stdout=out, stderr=err)
        meta.update(pid=process.pid, status="interactive" if args.gui else "running")
        save()
        if args.gui:
            return 0
        try:
            code = process.wait(timeout=args.timeout)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            meta["status"] = "timeout"
            save()
            return 1
    return finish_run(args, folder, world, mesh_dir, code, meta)


def finish_run(args, folder, world, mesh_dir, code, meta):
    """Audit a finished Webots process, including a run monitored from an existing PID."""
    from raspberry_pi.task_plan import competition_task
    result = folder / "result.json"
    passed = False
    path_check = {}
    release_check = {}
    if args.mobile_cycle and (folder / "mobile_path.csv").is_file():
        from .lx01_path_audit import audit_path
        try:
            path_check = audit_path(folder, world, mesh_dir=mesh_dir)
        except (ValueError, KeyError, OSError) as error:
            path_check = {"ok": False, "error": str(error)}
        (folder / "path_audit.json").write_text(json.dumps(path_check, indent=2, allow_nan=False), encoding="utf8")
    if args.mobile_cycle:
        from .lx01_release_audit import audit_release
        try:
            if args.batches == 2:
                from .lx01_mission_audit import audit_mission
                release_check = audit_mission(folder, args.task_code)
                (folder / "mission_audit.json").write_text(json.dumps(release_check, indent=2, allow_nan=False), encoding="utf8")
            elif args.items == 3:
                from .lx01_cargo_audit import audit_cargo
                order = competition_task(args.task_code)["batches"][0] if args.task_code else [1, 2, 3]
                release_check = audit_release(folder, args.bench_destination, order=order)
                cargo_check = audit_cargo(folder, order, release_check)
                (folder / "cargo_audit.json").write_text(json.dumps(cargo_check, indent=2, allow_nan=False), encoding="utf8")
                release_check["ok"] = release_check["ok"] and cargo_check["ok"]
            else:
                release_check = audit_release(folder, args.bench_destination, retrieve=args.revised_step)
        except (ValueError, KeyError, OSError) as error:
            release_check = {"ok": False, "error": str(error)}
        (folder / "release_audit.json").write_text(json.dumps(release_check, indent=2, allow_nan=False), encoding="utf8")
    if code == 0 and result.is_file():
        try:
            devices = json.loads(result.read_text(encoding="utf-8"))
            if args.parked_check:
                passed = devices.get("status") == "passed" and devices.get("mode") == "parked_check"
            elif args.mobile_cycle:
                qr_ok = True
                if args.task_code is not None:
                    from .lx01_qr import audit_qr
                    qr = audit_qr(folder, devices, args.task_code)
                    (folder / "qr_audit.json").write_text(json.dumps(qr, indent=2, allow_nan=False), encoding="utf8")
                    from .lx01_task_display import audit_task_display
                    panel = audit_task_display(folder, devices, args.task_code, items=args.items, batches=args.batches)
                    (folder / "display_audit.json").write_text(json.dumps(panel, indent=2), encoding="utf8")
                    qr_ok = qr["confirmed"] and panel["ok"]
                complete = True
                if args.batches == 2:
                    from .lx01_station_audit import audit_step_stations
                    from .lx01_clearance import audit_clearance
                    schedule = ("departure", "qr", "raw", "roughing", "staging", "raw", "roughing", "staging")
                    stations = audit_step_stations(folder, devices.get("landmark_fixes", []), schedule)
                    (folder / "station_audit.json").write_text(json.dumps(stations, indent=2), encoding="utf8")
                    clearance = audit_clearance(folder, world)
                    (folder / "clearance_audit.json").write_text(json.dumps(clearance, indent=2), encoding="utf8")
                    complete = stations["ok"] and clearance["sampled_ok"]
                passed = (complete and devices.get("status") == "passed" and devices.get("mode") == "mobile_cycle"
                          and path_check.get("ok") is True and release_check.get("ok") is True and qr_ok)
            elif args.pick_place:
                passed = devices.get("status") == "passed" and devices.get("mode") == "pick_place"
            elif args.deploy_probe:
                passed = devices.get("status") == "passed" and devices.get("mode") == "deploy_probe"
            elif args.coverage_probe:
                passed = devices.get("status") == "passed" and devices.get("mode") == "coverage_probe"
            else:
                ranges = audit_run(folder, PROJECT)
                passed = (devices.get("status") == "passed" and ranges["ok"]
                          and all((folder / f"{phase}.png").is_file() for phase in ("initial", "actuated", "materials")))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            meta["error"] = str(exc)
    meta.update(returncode=code, status="passed" if passed else "failed")
    (folder / "run_meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf8")
    print(meta["status"], flush=True)
    return 0 if passed else 1
