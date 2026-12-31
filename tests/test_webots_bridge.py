"""Webots 桥接的少量针对性单元测试（mock 进程，不是 Webots 集成验收）。

覆盖：路径白名单、任务状态机/失败上报、结果新鲜度判定。

运行：
    .\\.local\\webots-python\\Scripts\\python.exe -m unittest tests.test_webots_bridge -v

说明：临时目录遵循 Python tempfile 的 TMPDIR/TEMP 设置，
测试不启动真实 Webots，不接触硬件，不构成仿真集成验收。
"""

from __future__ import annotations

import json
import os
import tempfile
import sys
import time
import unittest
from contextlib import contextmanager
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from simulation.webots.bridge.job_manager import (  # noqa: E402
    BridgeConfig,
    BridgeConfigError,
    JobManager,
    RESULT_SCHEMA,
    validate_world_path,
)

@contextmanager
def workspace_tmp():
    with tempfile.TemporaryDirectory() as directory:
        yield Path(directory)


class FakeProcess:
    """最小进程替身：可选副作用后返回指定退出码。"""

    def __init__(self, returncode: int = 0, on_wait=None, pid: int = 4242):
        self.returncode = returncode
        self._on_wait = on_wait
        self.pid = pid
        self.killed = False

    def wait(self, timeout: float | None = None) -> int:
        if self._on_wait is not None:
            self._on_wait()
        return self.returncode

    def kill(self) -> None:
        self.killed = True


def make_config(root: Path, **overrides) -> BridgeConfig:
    webots_home = root / ".local" / "Webots"
    exe = webots_home / "msys64" / "mingw64" / "bin" / "webots-bin.exe"
    exe.parent.mkdir(parents=True, exist_ok=True)
    exe.write_bytes(b"stub")
    (webots_home / "resources").mkdir(parents=True, exist_ok=True)
    (webots_home / "resources" / "version.txt").write_text("R2025a\n", encoding="utf-8")
    world = root / "simulation" / "webots" / "worlds" / "car_smoke.wbt"
    world.parent.mkdir(parents=True, exist_ok=True)
    world.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
    python_exe = root / ".local" / "webots-python" / "Scripts" / "python.exe"
    python_exe.parent.mkdir(parents=True, exist_ok=True)
    python_exe.write_bytes(b"stub")
    localappdata = root / ".local" / "webots-setup" / "temp"
    localappdata.mkdir(parents=True, exist_ok=True)
    values = dict(
        project_root=root,
        webots_home=webots_home,
        webots_exe=exe,
        python_exe=python_exe,
        world_path=world,
        run_root=root / "logs" / "webots",
        localappdata=localappdata,
        port=18349,
        timeout_s=30.0,
    )
    values.update(overrides)
    return BridgeConfig(**values)


def write_result(run_dir: Path, job_id: str, *, status: str = "ok", started: float | None = None) -> dict:
    images = run_dir / "images"
    images.mkdir(parents=True, exist_ok=True)
    payload_images = {}
    for name in ("front_camera", "arm_camera"):
        path = images / f"{name}_final.png"
        path.write_bytes(b"\x89PNG\r\n\x1a\n" + name.encode())
        payload_images[name] = {"path": str(path), "bytes": path.stat().st_size}
    data = {
        "schema": RESULT_SCHEMA,
        "status": status,
        "job_id": job_id,
        "run_dir": str(run_dir),
        "started_at_unix": time.time() if started is None else started,
        "checks": {"sim_time_advanced": status == "ok"},
        "errors": [] if status == "ok" else ["simulated failure"],
        "samples": [{"step": 26, "sim_time_s": 0.832}],
        "images": payload_images,
    }
    (run_dir / "result.json").write_text(json.dumps(data), encoding="utf-8")
    return data


class PathConstraintTests(unittest.TestCase):
    def test_world_outside_worlds_dir_rejected(self):
        with workspace_tmp() as root:
            make_config(root)
            rogue = root / "rogue.wbt"
            rogue.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
            with self.assertRaises(BridgeConfigError):
                validate_world_path(rogue, root)

    def test_world_outside_project_rejected(self):
        with workspace_tmp() as tmp:
            root = tmp / "proj"
            root.mkdir()
            make_config(root)
            outside = tmp / "other.wbt"
            outside.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
            with self.assertRaises(BridgeConfigError):
                validate_world_path(outside, root)

    def test_other_wbt_in_worlds_dir_rejected(self):
        with workspace_tmp() as root:
            make_config(root)
            other = root / "simulation" / "webots" / "worlds" / "other_smoke.wbt"
            other.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
            with self.assertRaises(BridgeConfigError):
                validate_world_path(other, root)

    def test_junction_escape_rejected(self):
        """junction/symlink 指向目录外时，按真实路径解析后必须拒绝。"""
        with workspace_tmp() as tmp:
            root = tmp / "proj"
            root.mkdir()
            make_config(root)
            outside_dir = tmp / "outside_worlds"
            outside_dir.mkdir()
            evil = outside_dir / "car_smoke.wbt"
            evil.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
            link = root / "simulation" / "webots" / "worlds" / "linked.wbt"
            try:
                os.symlink(evil, link)
            except (OSError, NotImplementedError, AttributeError):
                if os.name != "nt":
                    self.skipTest("当前平台不允许创建 symlink")
                result = __import__("subprocess").run(
                    ["cmd", "/c", "mklink", "/J", str(link), str(outside_dir)],
                    capture_output=True,
                    text=True,
                )
                if result.returncode != 0:
                    self.skipTest(f"无法创建 junction: {result.stderr or result.stdout}")
            with self.assertRaises(BridgeConfigError):
                validate_world_path(link, root)

    def test_executable_outside_install_rejected(self):
        with workspace_tmp() as root:
            config = make_config(root)
            rogue = root / "evil.exe"
            rogue.write_bytes(b"stub")
            with self.assertRaises(BridgeConfigError):
                make_config(root, webots_exe=rogue)
            self.assertIsNotNone(config)

    def test_hostile_executable_name_rejected(self):
        with workspace_tmp() as root:
            config = make_config(root)
            rogue = config.webots_home / "msys64" / "mingw64" / "bin" / "powershell.exe"
            rogue.write_bytes(b"stub")
            with self.assertRaises(BridgeConfigError):
                make_config(root, webots_exe=rogue)

    def test_run_root_must_be_under_logs(self):
        with workspace_tmp() as root:
            make_config(root)
            with self.assertRaises(BridgeConfigError):
                make_config(root, run_root=root / "elsewhere")

    def test_command_keeps_paths_as_single_argv(self):
        with workspace_tmp() as tmp:
            root = tmp / "dir with space"
            root.mkdir()
            config = make_config(root)
            argv = config.command(config.run_root)
            self.assertEqual(argv[0], str(config.webots_exe))
            self.assertEqual(argv[-1], str(config.world_path))
            self.assertIn("--batch", argv)
            self.assertIn("--mode=fast", argv)
            self.assertTrue(any(arg.startswith("--port=") for arg in argv))
            self.assertIn("dir with space", str(config.world_path))
            self.assertTrue(any("dir with space" in arg for arg in argv))
            # 每个含空格路径保持为单个 argv，而不是被拆成多段
            self.assertEqual(sum(1 for arg in argv if "dir with space" in arg), 2)

    def test_environment_prepends_webots_bin_and_sets_localappdata(self):
        with workspace_tmp() as root:
            config = make_config(root)
            env = config.environment(root / "logs" / "webots" / "j", "job-1")
            sep = ";" if os.name == "nt" else ":"
            parts = env["PATH"].split(sep)
            self.assertEqual(Path(parts[0]), config.webots_home / "msys64" / "mingw64" / "bin")
            self.assertIn(
                str(config.webots_home / "msys64" / "mingw64" / "bin" / "cpp"), parts
            )
            self.assertEqual(Path(env["LOCALAPPDATA"]), config.localappdata)
            self.assertEqual(env["WEBOTS_SMOKE_JOB_ID"], "job-1")
            self.assertEqual(Path(env["WEBOTS_SMOKE_RUN_DIR"]), root / "logs" / "webots" / "j")


class JobStateTests(unittest.TestCase):
    def test_missing_result_is_failure(self):
        with workspace_tmp() as root:
            config = make_config(root)
            manager = JobManager(config, popen_factory=lambda *a, **k: FakeProcess())
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("result.json", payload["error"])

    def test_result_written_during_run_is_accepted(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                run_dir = Path(kwargs["env"]["WEBOTS_SMOKE_RUN_DIR"])
                job_id = kwargs["env"]["WEBOTS_SMOKE_JOB_ID"]

                def on_wait():
                    write_result(run_dir, job_id)

                return FakeProcess(on_wait=on_wait)

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "succeeded", payload)
            self.assertTrue(payload["result"]["checks"]["sim_time_advanced"])

    def test_stale_result_file_is_rejected(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                run_dir = Path(kwargs["env"]["WEBOTS_SMOKE_RUN_DIR"])
                job_id = kwargs["env"]["WEBOTS_SMOKE_JOB_ID"]
                data = write_result(run_dir, job_id)
                old = time.time() - 3600
                result_path = run_dir / "result.json"
                result_path.write_text(json.dumps(data), encoding="utf-8")
                os.utime(result_path, (old, old))
                return FakeProcess()

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("旧结果", payload["error"])

    def test_result_with_other_job_id_is_rejected(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                run_dir = Path(kwargs["env"]["WEBOTS_SMOKE_RUN_DIR"])
                write_result(run_dir, "some-other-job")
                return FakeProcess()

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("job_id", payload["error"])

    def test_controller_reported_failure_is_not_success(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                run_dir = Path(kwargs["env"]["WEBOTS_SMOKE_RUN_DIR"])
                job_id = kwargs["env"]["WEBOTS_SMOKE_JOB_ID"]
                write_result(run_dir, job_id, status="failed")
                return FakeProcess(returncode=1)

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("simulated failure", payload["error"])

    def test_nonzero_exit_with_ok_result_is_failure(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                run_dir = Path(kwargs["env"]["WEBOTS_SMOKE_RUN_DIR"])
                job_id = kwargs["env"]["WEBOTS_SMOKE_JOB_ID"]
                write_result(run_dir, job_id)
                return FakeProcess(returncode=3)

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("退出码", payload["error"])

    def test_launch_exception_is_reported(self):
        with workspace_tmp() as root:
            config = make_config(root)

            def popen(cmd, **kwargs):
                raise FileNotFoundError("webots missing")

            manager = JobManager(config, popen_factory=popen)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "failed")
            self.assertIn("webots missing", payload["error"])

    def test_second_run_while_active_is_rejected(self):
        with workspace_tmp() as root:
            config = make_config(root)
            gate = []

            class BlockingProcess(FakeProcess):
                def wait(self, timeout=None):
                    while not gate:
                        time.sleep(0.01)
                    return 0

            manager = JobManager(config, popen_factory=lambda *a, **k: BlockingProcess())
            first = manager.run_smoke()
            second = manager.run_smoke()
            self.assertTrue(first["accepted"])
            self.assertFalse(second["accepted"])
            self.assertEqual(second["job_id"], first["job_id"])
            gate.append(True)
            manager._thread.join(timeout=10)

    def test_stop_job_marks_stopped(self):
        with workspace_tmp() as root:
            config = make_config(root)
            started = []

            class BlockingProcess(FakeProcess):
                def wait(self, timeout=None):
                    started.append(True)
                    while not self.killed:
                        time.sleep(0.01)
                    return -9

            process = BlockingProcess()
            manager = JobManager(config, popen_factory=lambda *a, **k: process)
            launched = manager.run_smoke()
            for _ in range(300):
                if started:
                    break
                time.sleep(0.01)
            stopped = manager.stop_job(launched["job_id"])
            self.assertTrue(stopped["stopped"])
            manager._thread.join(timeout=10)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "stopped")

    def test_timeout_is_reported(self):
        with workspace_tmp() as root:
            config = make_config(root, timeout_s=0.3)

            class SlowProcess(FakeProcess):
                def wait(self, timeout=None):
                    raise __import__("subprocess").TimeoutExpired("webots", timeout)

            manager = JobManager(config, popen_factory=lambda *a, **k: SlowProcess())
            launched = manager.run_smoke()
            manager._thread.join(timeout=15)
            payload = manager.get_result(launched["job_id"])
            self.assertEqual(payload["status"], "timeout")
            self.assertIn("超过", payload["error"])

    def test_shutdown_kills_only_own_active_job(self):
        with workspace_tmp() as root:
            config = make_config(root)
            started = []

            class BlockingProcess(FakeProcess):
                def wait(self, timeout=None):
                    started.append(True)
                    while not self.killed:
                        time.sleep(0.01)
                    return -9

            process = BlockingProcess()
            manager = JobManager(config, popen_factory=lambda *a, **k: process)
            launched = manager.run_smoke()
            for _ in range(300):
                if started:
                    break
                time.sleep(0.01)
            info = manager.shutdown()
            self.assertTrue(info["shutdown"])
            self.assertEqual(info["job_id"], launched["job_id"])
            self.assertEqual(info["status"], "stopped")
            self.assertTrue(process.killed)

    def test_shutdown_does_not_touch_finished_job(self):
        with workspace_tmp() as root:
            config = make_config(root)

            class FinishedProcess(FakeProcess):
                def poll(self):
                    return 0

                def wait(self, timeout=None):
                    return 0

                def kill(self):
                    raise AssertionError("已完成任务的进程不应被 kill")

            process = FinishedProcess()
            manager = JobManager(config, popen_factory=lambda *a, **k: process)
            launched = manager.run_smoke()
            manager._thread.join(timeout=10)
            info = manager.shutdown()
            self.assertFalse(info["was_running"])
            self.assertFalse(info["terminated_process"])
            payload = manager.get_result(launched["job_id"])
            # 已完成任务的状态不得被 shutdown 改成 stopped
            self.assertEqual(payload["status"], "failed")
            self.assertIn("result.json", payload["error"])

    def test_terminate_skips_already_exited_popen(self):
        import subprocess as sp

        finished = sp.Popen(["cmd", "/c", "exit 0"])
        finished.wait()
        JobManager._terminate(finished)
        self.assertIsNotNone(finished.poll())

    def test_unknown_job_id_is_not_found(self):
        with workspace_tmp() as root:
            config = make_config(root)
            manager = JobManager(config, popen_factory=lambda *a, **k: FakeProcess())
            payload = manager.get_result("does-not-exist")
            self.assertFalse(payload["found"])
            self.assertEqual(payload["status"], "unknown")

    def test_missing_webots_is_reported_by_discover(self):
        with workspace_tmp() as tmp:
            root = tmp / "proj"
            root.mkdir()
            with self.assertRaises(BridgeConfigError) as ctx:
                BridgeConfig.discover(
                    project_root=root,
                    environ={"LOCALAPPDATA": str(tmp / "emptyappdata")},
                )
            self.assertIn("未发现 Webots", str(ctx.exception))


if __name__ == "__main__":
    unittest.main(verbosity=2)
