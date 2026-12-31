"""Parked task camera and QR fixture for the mobile STEP assembly."""

from .vision import camera_bgr, decode_task

READ_POSE = (.91, 0., 0.)
EAST_CORNER = (.91, .96, 0.)


def add_task_station(source, run, task_code, blank):
    from .lx01_task_display import DISPLAY_NODE
    import qrcode
    from PIL import Image
    from raspberry_pi.task_plan import competition_task
    from ..arena.material import material_shape
    from ..arena.model import load_config
    from ..arena.world import _look_at_rotation, _vec
    from .manipulation_scene import task_board

    task = competition_task(task_code)
    texture = run / "textures/task.png"
    texture.parent.mkdir(exist_ok=True)
    if blank:
        image = Image.new("RGB", (512, 512), "white")
    else:
        image = qrcode.make(task_code, box_size=12, border=4).resize((512,512), Image.Resampling.NEAREST)
    image.save(texture)
    source = task_board(source, texture)
    # One free workpiece for the single-item bench. Only its material appearance
    # changes. The controller must recover the requested colour from the camera.
    colour = load_config()["colors"][str(task["batches"][0][0])]["rgb"]
    marker = source.index("DEF PICK_MATERIAL Solid")
    source = source[:marker] + source[marker:].replace(material_shape((.8, .08, .06)), material_shape(colour), 1)
    # Provisional camera on the front deck. +X is forward in this driving model.
    eye = (.115, 0., .110)
    aim = (1.35 - READ_POSE[0], 0., .300)
    source = source.replace("  inspectionDevices [", f"""  inspectionDevices [
    {DISPLAY_NODE}
    Camera {{
      name "lx01_task_camera"
      translation {_vec(eye)}
      rotation {_vec(_look_at_rotation(eye, aim, (0, 0, 1)))}
      width 640 height 480 fieldOfView .80 near .01 far 2
    }}""", 1)
    return source


def scan_task(robot, camera):
    if robot.competition_cycle:
        from .lx01_station_stops import step_station_stop
        step_station_stop(robot, "qr", READ_POSE)
    else:
        robot.go("qr_east_corner", EAST_CORNER)
        robot.go("qr_park", READ_POSE)
    robot.phase = "qr_read"
    robot.drive.command((0., 0., 0.))
    period = 16 * robot.dt
    camera.enable(period)
    previous = None
    frames = []
    robot.result["qr_frames"] = frames
    try:
        for index in range(8):
            peak = 0.
            for _ in range(period // robot.dt):
                robot.step()
                peak = max(peak, *map(abs, robot.drive.rates))
            name = f"qr_{index:02d}.png"
            if camera.saveImage(str(robot.out / name), 100) != 0:
                raise RuntimeError("could not save QR camera exposure")
            hit = decode_task(camera_bgr(camera), quarter_turn=True) if peak <= .05 else None
            valid = hit is not None and hit["format"] == "competition-four-group"
            frames.append({"time_s": robot.s.getTime(), "image": name, "peak_wheel_rad_s": peak,
                           "text": hit["text"] if valid else None})
            if valid and previous == hit["text"]:
                from .lx01_task_display import OnboardDisplay
                robot.task_display = OnboardDisplay(robot, hit["text"])
                robot.result["observed_task"] = hit
                robot.note("qr_confirmed", text=hit["text"], first_colour=hit["batches"][0][0],
                           corners_px=hit["corners_px"], exposure_interval_s=period / 1000)
                break
            previous = hit["text"] if valid else None
        else:
            robot.note("qr_unreadable", exposures=len(frames))
            raise RuntimeError("no confirmed four-group QR at parked station")
    finally:
        camera.disable()
    robot.go("qr_depart_east_corner", EAST_CORNER, transit=True)
    return hit


def audit_qr(folder, result, expected):
    """Replay saved camera pixels and verify the station stop against the trajectory."""
    import csv
    import cv2

    rows = result.get("qr_frames", [])
    events = result.get("events", [])
    with (folder / "mobile_path.csv").open(encoding="utf8", newline="") as stream:
        samples = [r for r in csv.DictReader(stream) if r["phase"] == "qr_read"]
    peak_wheel = max((abs(float(r["w_" + wheel])) for r in samples
                      for wheel in ("fl", "fr", "rl", "rr")), default=None)
    replay = []
    for i, row in enumerate(rows):
        if row["image"] != f"qr_{i:02d}.png" or not (folder / row["image"]).is_file():
            raise ValueError("missing QR exposure")
        image = cv2.imread(str(folder / row["image"]))
        if image is None:
            raise ValueError("invalid QR image")
        hit = decode_task(image, quarter_turn=True)
        replay.append(hit["text"] if hit and hit["format"] == "competition-four-group" else None)
    arrived = any(e["event"] == "park" and e.get("station") in ("qr_park", "qr_work") and
                  e["stop_error_m"] <= .030 for e in events)
    stationary = (arrived and peak_wheel is not None and peak_wheel <= .05 and
                  all(r["peak_wheel_rad_s"] <= .05 for r in rows))
    t = [r["time_s"] for r in rows]
    spacing = bool(t) and all(abs(b - a - .064) < 1e-6 for a, b in zip(t, t[1:]))
    expected_first = int(expected[0])
    first = next((e for e in events if e["event"] == "camera_target"), None)
    confirmed = (stationary and spacing and 2 <= len(rows) <= 8 and
                 replay[-2:] == [expected, expected] and
                 result.get("observed_task", {}).get("text") == expected and
                 first is not None and first["colour"] == expected_first and first["time_s"] > t[-1])
    inhibited = (stationary and spacing and len(rows) == 8 and all(hit is None for hit in replay)
                 and first is None and not any(e["event"] == "lift" for e in events)
                 and "observed_task" not in result and result.get("ok") is False and
                 result.get("reason") == "no confirmed four-group QR at parked station")
    return {"confirmed": confirmed, "unreadable_stopped": inhibited, "parked": stationary,
            "peak_path_wheel_rad_s": peak_wheel, "distinct_exposures": spacing,
            "texts_from_saved_images": replay, "first_pick_colour": first["colour"] if first else None}
