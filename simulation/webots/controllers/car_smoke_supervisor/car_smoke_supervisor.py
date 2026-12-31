"""car_smoke Supervisor controller (Webots R2025a).

有限步数运行最小验收场景：读取真实相机图像、二维激光扫描和航向传感器，
由 Supervisor 平移简化机械臂节点，最后把采样与图像写到运行目录并退出。

这不是比赛控制、不是 D500/真实麦轮模型，也不做二维码解码。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import time
import traceback

from controller import Supervisor

# 有限步数预算：LOOP_STEPS(260) 运动采样 + FRAMING_STEPS(3) 末帧取景 = 263 步。
# 32 ms 基本步长 * 263 ≈ 8.416 s 仿真时间。
BASIC_STEP_MS = 32
FRAMING_STEPS = 3
LOOP_STEPS = 260
TOTAL_STEPS = LOOP_STEPS + FRAMING_STEPS  # 263
SAMPLE_EVERY = 26

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
DEFAULT_LOG_ROOT = os.path.join(PROJECT_ROOT, "logs", "webots")

# 只记录实际朝向，便于人工核对图像；不做任何二维码解码。
ORIENTATION_NOTE = {
    "front_camera": "Camera default +X, no rotation: looks along +X at the QR placeholder.",
    "arm_camera": "Camera rotated +90 deg about Y: looks along -Z (straight down at the block).",
}


def resolve_run_dir() -> str:
    """运行目录优先取桥接传入的环境变量，否则落在项目 logs/webots 下。"""
    configured = os.environ.get("WEBOTS_SMOKE_RUN_DIR", "").strip()
    if configured:
        return os.path.abspath(configured)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    return os.path.join(DEFAULT_LOG_ROOT, f"manual-{stamp}-{os.getpid()}")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def save_camera_image(camera, name: str, filename: str, result: dict, *, capture_step: int, capture_note: str) -> bool:
    """保存一帧真实相机图像；Webots saveImage 返回 0 表示成功。"""
    if camera is None:
        result["errors"].append(f"{name} missing, cannot save image")
        return False
    try:
        ret = camera.saveImage(filename, 100)
    except Exception as exc:  # noqa: BLE001 - 记录真实失败原因
        result["errors"].append(f"{name} saveImage exception: {exc!r}")
        return False
    if ret != 0 or not os.path.isfile(filename):
        result["errors"].append(
            f"{name} saveImage failed (return={ret}, exists={os.path.isfile(filename)})"
        )
        return False
    with open(filename, "rb") as handle:
        data = handle.read()
    result["images"][name] = {
        "path": filename,
        "bytes": len(data),
        "sha256": sha256_bytes(data),
        "width": camera.getWidth(),
        "height": camera.getHeight(),
        "orientation": ORIENTATION_NOTE[name],
        "capture_step": capture_step,
        "capture_note": capture_note,
    }
    return True


def image_stats(image) -> dict:
    """对真实相机像素做统计，用于证明采样不是常数占位。"""
    if not image:
        return {"available": False}
    pixels = 0
    total = 0
    minimum = 255
    maximum = 0
    distinct = set()
    # image 为 [width][height][channels]
    for column in image:
        for pixel in column:
            for channel in pixel[:3]:
                total += channel
                pixels += 1
                if channel < minimum:
                    minimum = channel
                if channel > maximum:
                    maximum = channel
                if len(distinct) < 256:
                    distinct.add(channel)
    if pixels == 0:
        return {"available": False}
    return {
        "available": True,
        "pixel_samples": pixels,
        "mean": round(total / pixels, 3),
        "min": minimum,
        "max": maximum,
        "distinct_levels": len(distinct),
    }


def main() -> int:
    run_dir = resolve_run_dir()
    images_dir = os.path.join(run_dir, "images")
    os.makedirs(images_dir, exist_ok=True)

    result = {
        "schema": "car_smoke_result/v1",
        "status": "failed",
        "job_id": os.environ.get("WEBOTS_SMOKE_JOB_ID", ""),
        "run_dir": run_dir,
        "started_at_unix": round(time.time(), 3),
        "world": "simulation/webots/worlds/car_smoke.wbt",
        "webots_version": os.environ.get("WEBOTS_VERSION", ""),
        "model_note": (
            "minimal self-contained Webots R2025a smoke scene: simplified four-wheel "
            "skid-steer car, generic 2D lidar placeholder, generic InertialUnit. "
            "Not a Leishen D500 model, not a real mecanum wheel model, and no QR decoding."
        ),
        "limits": {
            "basic_time_step_ms": BASIC_STEP_MS,
            "loop_steps": LOOP_STEPS,
            "framing_steps": FRAMING_STEPS,
            "total_steps": TOTAL_STEPS,
            "sample_every_steps": SAMPLE_EVERY,
            "budget_note": (
                "总预算 = 260 运动/采样步 + 3 末帧取景步 = 263 步；"
                "finite_step_budget 校验 step_count <= 263。"
            ),
        },
        "images": {},
        "samples": [],
        "errors": [],
        "checks": {},
    }

    supervisor = None
    try:
        supervisor = Supervisor()
        robot = supervisor
        timestep = int(robot.getBasicTimeStep())

        devices = {}
        for name in ("front_camera", "arm_camera", "lidar_2d", "heading_imu"):
            device = robot.getDevice(name)
            if device is None:
                result["errors"].append(f"missing device: {name}")
            else:
                devices[name] = device
        for wheel in ("fl", "fr", "rl", "rr"):
            device = robot.getDevice(f"wheel_{wheel}_sensor")
            if device is None:
                result["errors"].append(f"missing device: wheel_{wheel}_sensor")
            else:
                devices[f"wheel_{wheel}_sensor"] = device

        motors = {}
        for wheel in ("fl", "fr", "rl", "rr"):
            motor = robot.getDevice(f"wheel_{wheel}_drive")
            if motor is None:
                result["errors"].append(f"missing motor: wheel_{wheel}_drive")
            else:
                motor.setPosition(float("inf"))
                motors[wheel] = motor

        for name in ("front_camera", "arm_camera", "lidar_2d", "heading_imu"):
            device = devices.get(name)
            if device is not None:
                device.enable(timestep)
        for wheel in ("fl", "fr", "rl", "rr"):
            sensor = devices.get(f"wheel_{wheel}_sensor")
            if sensor is not None:
                sensor.enable(timestep)

        arm = robot.getFromDef("ARM_LINK")
        car = robot.getFromDef("CAR")
        arm_x, arm_y = 0.25, 0.12
        arm_start_z = 0.36

        wheel_speed = 2.4  # rad/s，简化直行
        turn_speed = 1.6

        # 命中判据：物块在世界 (-0.6, 0.12)，车体初始位于 (-0.85, 0, ...) 且朝 +X，
        # 因此开局时机械臂末端正好位于物块上方。先静止下降并取图，再开始行驶。
        hold_steps = 20
        arm_capture_step = hold_steps

        step_index = 0
        time_history = []
        arm_image_saved = False
        while step_index < LOOP_STEPS:
            # 分阶段：静止下降取图 -> 直行 -> 原地转向（提供真实航向变化）-> 末段静止。
            if step_index < hold_steps:
                for motor in motors.values():
                    motor.setVelocity(0)
            elif step_index < 120:
                for motor in motors.values():
                    motor.setVelocity(wheel_speed)
            elif step_index < 200:
                for side, motor in motors.items():
                    motor.setVelocity(turn_speed if side in ("fl", "rl") else -turn_speed)
            else:
                for motor in motors.values():
                    motor.setVelocity(0)

            if step_index < hold_steps:
                # 从 0.36 m 降到 0.22 m；物块顶面 0.07 m，末端相机在 -0.03 m 处，仍在物块上方。
                arm_z = arm_start_z - (step_index / float(hold_steps)) * 0.14
            elif step_index < 90:
                arm_z = (arm_start_z - 0.14) + ((step_index - hold_steps) / 70.0) * 0.07
            else:
                arm_z = (arm_start_z - 0.07) + ((step_index - 90) / 170.0) * 0.07

            if arm is not None:
                arm.getField("translation").setSFVec3f([arm_x, arm_y, arm_z])

            if robot.step(timestep) == -1:
                result["errors"].append(f"simulation stopped at step {step_index}")
                break
            step_index += 1
            time_history.append(round(robot.getTime(), 6))

            if step_index % SAMPLE_EVERY == 0:
                result["samples"].append(sample_once(robot, devices, step_index, time_history))

            # 机械臂在物块正上方且已下降时抓一帧向下相机图像。
            if not arm_image_saved and step_index == arm_capture_step:
                if save_camera_image(
                    devices.get("arm_camera"),
                    "arm_camera",
                    os.path.join(images_dir, "arm_camera_final.png"),
                    result,
                    capture_step=step_index,
                    capture_note="arm lowered over block; supervisor-moved Transform",
                ):
                    arm_image_saved = True

        if motors:
            for motor in motors.values():
                motor.setVelocity(0)

        # 末帧把车体摆回已知朝 +X 的取景位姿，确保前向相机正对二维码占位板。
        # 这是 Supervisor 显式设定的取景位姿，结果中如实记录，不代表导航或控制能力。
        framing_applied = False
        if car is not None:
            try:
                # 取景前把机械臂收回，避免遮挡前向相机的二维码占位板视野。
                if arm is not None:
                    arm.getField("translation").setSFVec3f([arm_x, arm_y, arm_start_z])
                car.getField("translation").setSFVec3f([0.15, 0.0, 0.071])
                car.getField("rotation").setSFRotation([0.0, 0.0, 1.0, 0.0])
                car.resetPhysics()
                for _ in range(FRAMING_STEPS):
                    if robot.step(timestep) == -1:
                        break
                    step_index += 1
                    time_history.append(round(robot.getTime(), 6))
                framing_applied = True
            except Exception as exc:  # noqa: BLE001 - 记录真实失败原因
                result["errors"].append(f"supervisor framing exception: {exc!r}")

        result["framing"] = {
            "applied": framing_applied,
            "translation": [0.15, 0.0, 0.071],
            "rotation_axis_angle": [0.0, 0.0, 1.0, 0.0],
            "note": (
                "末帧由 Supervisor 显式摆位（并收回机械臂）以固定取景，仅用于让前向相机对准二维码占位板；"
                "不代表导航、定位或比赛控制能力。"
            ),
        }

        # 最终额外采样一次（末帧，不复用前面帧）。
        final_index = step_index
        final_sample = sample_once(robot, devices, final_index, time_history)
        result["samples"].append(final_sample)

        save_camera_image(
            devices.get("front_camera"),
            "front_camera",
            os.path.join(images_dir, "front_camera_final.png"),
            result,
            capture_step=final_index,
            capture_note="final framed pose facing +X toward QR placeholder",
        )
        if not arm_image_saved:
            save_camera_image(
                devices.get("arm_camera"),
                "arm_camera",
                os.path.join(images_dir, "arm_camera_final.png"),
                result,
                capture_step=final_index,
                capture_note="fallback final frame; arm capture step missed",
            )

        result["checks"] = evaluate_checks(result, time_history, step_index)
        result["finished_at_unix"] = round(time.time(), 3)
        result["status"] = "ok" if all(result["checks"].values()) else "failed"
        if result["status"] != "ok":
            failed = [key for key, value in result["checks"].items() if not value]
            result["errors"].append("failed checks: " + ", ".join(failed))
    except Exception as exc:  # noqa: BLE001 - 保留真实异常以便如实上报
        result["status"] = "failed"
        result["errors"].append(f"{type(exc).__name__}: {exc}")
        result["traceback"] = traceback.format_exc()
    finally:
        with open(os.path.join(run_dir, "result.json"), "w", encoding="utf-8") as handle:
            json.dump(result, handle, ensure_ascii=False, indent=2)
        if supervisor is not None:
            try:
                supervisor.simulationQuit(0 if result["status"] == "ok" else 1)
            except Exception:  # noqa: BLE001 - 退出清理不应掩盖真实结果
                pass
    return 0


def sample_once(robot, devices, step_index: int, time_history) -> dict:
    sample = {
        "step": step_index,
        "sim_time_s": round(robot.getTime(), 6),
        "wall_clock_unix": round(time.time(), 3),
    }

    camera = devices.get("front_camera")
    if camera is not None and camera.getImage() is not None:
        sample["front_camera"] = image_stats(camera.getImageArray())

    camera = devices.get("arm_camera")
    if camera is not None and camera.getImage() is not None:
        sample["arm_camera"] = image_stats(camera.getImageArray())

    imu = devices.get("heading_imu")
    if imu is not None:
        roll, pitch, yaw = imu.getRollPitchYaw()
        sample["heading_rad"] = [round(roll, 6), round(pitch, 6), round(yaw, 6)]

    lidar = devices.get("lidar_2d")
    if lidar is not None:
        ranges = lidar.getRangeImage()
        if ranges:
            values = list(ranges)
            sample["lidar"] = {
                "points": len(values),
                "min_m": round(min(values), 4),
                "max_m": round(max(values), 4),
                "mean_m": round(sum(values) / len(values), 4),
                "finite_points": sum(1 for value in values if math.isfinite(value)),
            }

    positions = {}
    for wheel in ("fl", "fr", "rl", "rr"):
        sensor = devices.get(f"wheel_{wheel}_sensor")
        if sensor is not None:
            positions[wheel] = round(sensor.getValue(), 6)
    if positions:
        sample["wheel_positions_rad"] = positions

    if len(time_history) >= 2:
        sample["sim_time_delta_s"] = round(time_history[-1] - time_history[0], 6)
    return sample


def evaluate_checks(result: dict, time_history, step_count: int) -> dict:
    samples = result["samples"]
    front = [s.get("front_camera", {}) for s in samples]
    arm = [s.get("arm_camera", {}) for s in samples]
    lidar = [s.get("lidar", {}) for s in samples]
    heading = [s.get("heading_rad") for s in samples if "heading_rad" in s]
    wheels = [s.get("wheel_positions_rad", {}) for s in samples]

    def varied(values):
        unique = {round(float(value), 4) for value in values if value is not None}
        return len(unique) > 1

    def has_contrast(item: dict) -> bool:
        return item.get("available", False) and (item.get("max", 0) - item.get("min", 0)) > 0

    checks = {
        "sim_time_advanced": bool(time_history)
        and len(time_history) > 1
        and time_history[-1] > time_history[0],
        "front_camera_sampled": any(item.get("available") for item in front),
        "front_camera_not_flat": any(has_contrast(item) for item in front),
        "arm_camera_sampled": any(item.get("available") for item in arm),
        "arm_camera_not_flat": any(has_contrast(item) for item in arm),
        "lidar_sampled": bool(lidar) and all(item.get("points", 0) > 0 for item in lidar),
        "lidar_range_varied": varied([item.get("mean_m") for item in lidar]),
        "heading_sampled": bool(heading),
        "heading_changed": varied([item[2] for item in heading]) if heading else False,
        "wheel_odometry_changed": varied(
            [value for item in wheels for value in item.values()]
        )
        if wheels
        else False,
        "images_saved": len(result["images"]) == 2
        and all(
            item.get("bytes", 0) > 0 and item.get("capture_step", 0) > 0
            for item in result["images"].values()
        ),
        "finite_step_budget": step_count <= TOTAL_STEPS,
    }
    return checks


if __name__ == "__main__":
    sys.exit(main())
