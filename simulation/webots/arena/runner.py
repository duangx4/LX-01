"""Independent arena run manager.

This module does not touch the existing smoke MCP server or its world
whitelist.  It reuses the existing Webots discovery/environment conventions,
generates a fresh run directory under ``logs/webots-arena/<runid>``, launches
only its own child process, and rejects stale or mismatched results.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import time
import uuid
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Mapping

from ..bridge.job_manager import BridgeConfig, BridgeConfigError
from .layout import build_layout_with_obstacles, effective_config
from .model import (
    ConfigError,
    PROJECT_ROOT,
    canonical_json_bytes,
    config_file_sha256,
    load_config,
    sha256_bytes,
    sha256_file,
)
from .semantic import SEMANTIC_SCHEMA, build_semantic_map, semantic_map_text
from .world import build_world, validate_world_text

RESULT_SCHEMA = "car_arena_result/v1"
RUN_META_SCHEMA = "car_arena_run_meta/v1"
EXIT_OK = 0
EXIT_FAILED = 1
EXIT_TIMEOUT = 2
EXIT_NONZERO = 3
EXIT_STALE = 4


@dataclass
class ArtifactSet:
    run_dir: Path
    effective_path: Path
    world_path: Path
    map_path: Path
    config_sha256: str
    config_file_sha256: str
    world_sha256: str
    semantic_map_sha256: str
    world_text: str
    map_text: str
    obstacle_count: int
    seed: int


def _write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")


def _dump_json(path: Path, data: Any) -> None:
    _write_text(
        path,
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
    )


def write_artifacts(
    destination: str | os.PathLike[str],
    config: Mapping[str, Any],
    *,
    config_path: str | os.PathLike[str],
    seed: int | None = None,
    obstacle_count: int | None = None,
    effective_rel: str = "effective_config.json",
    world_rel: str = "worlds/car_arena.wbt",
    map_rel: str = "semantic_map.json",
    copy_controller: bool = False,
    controller_source: str | os.PathLike[str] | None = None,
    project_root: str | os.PathLike[str] | None = None,
    world_file: str = "worlds/car_arena.wbt",
) -> ArtifactSet:
    """Generate config, WBT and semantic map into ``destination``."""
    dest = Path(destination).resolve()
    layout, obstacles = build_layout_with_obstacles(
        config, seed=seed, obstacle_count=obstacle_count
    )
    effective = effective_config(config, layout, obstacles)
    config_sha = sha256_bytes(canonical_json_bytes(effective))
    world_text = build_world(
        layout,
        obstacles,
        config_sha256=config_sha,
        seed=layout.seed,
        obstacle_count=layout.obstacle_count,
    )
    problems = validate_world_text(world_text)
    if problems:
        raise ConfigError("生成的 WBT 未通过结构检查: " + "; ".join(problems))
    world_sha = sha256_bytes(world_text.encode("utf-8"))
    world_path = dest / world_rel
    map_path = dest / map_rel
    effective_path = dest / effective_rel
    root = Path(project_root).resolve() if project_root is not None else Path(PROJECT_ROOT)
    source = Path(config_path)
    if not source.is_file():
        raise ConfigError(f"配置文件不存在: {source}")
    file_sha = config_file_sha256(source)
    map_data = build_semantic_map(
        config,
        layout,
        obstacles,
        config_sha256=config_sha,
        config_file_sha256=file_sha,
        world_sha256=world_sha,
        world_file=world_file,
    )
    map_text = semantic_map_text(map_data)
    if map_data.get("schema") != SEMANTIC_SCHEMA:
        raise ConfigError("语义地图 schema 不正确")
    map_sha = sha256_bytes(map_text.encode("utf-8"))

    _dump_json(effective_path, effective)
    _write_text(world_path, world_text)
    _write_text(map_path, map_text)

    if copy_controller:
        if controller_source is None:
            controller_source = (
                root
                / "simulation"
                / "webots"
                / "controllers"
                / "arena_supervisor"
                / "arena_supervisor.py"
            )
        source_controller = Path(controller_source).resolve()
        if not source_controller.is_file():
            raise ConfigError(f"控制器源文件不存在: {source_controller}")
        target_controller = dest / "controllers" / "arena_supervisor" / "arena_supervisor.py"
        target_controller.parent.mkdir(parents=True, exist_ok=True)
        if source_controller != target_controller.resolve():
            shutil.copyfile(source_controller, target_controller)

    return ArtifactSet(
        run_dir=dest,
        effective_path=effective_path,
        world_path=world_path,
        map_path=map_path,
        config_sha256=config_sha,
        config_file_sha256=file_sha,
        world_sha256=world_sha,
        semantic_map_sha256=map_sha,
        world_text=world_text,
        map_text=map_text,
        obstacle_count=layout.obstacle_count,
        seed=layout.seed,
    )


@dataclass
class ArenaRuntime:
    project_root: Path
    webots_home: Path
    webots_exe: Path
    python_exe: Path
    localappdata: Path
    port: int
    timeout_s: float
    run_root: Path
    controller_source: Path
    config_path: Path

    def __post_init__(self) -> None:
        self.project_root = self.project_root.resolve()
        self.webots_home = self.webots_home.resolve()
        self.webots_exe = self.webots_exe.resolve()
        self.python_exe = self.python_exe.resolve()
        self.localappdata = self.localappdata.resolve()
        self.run_root = self.run_root.resolve()
        self.controller_source = self.controller_source.resolve()
        self.config_path = self.config_path.resolve()
        if not _is_within(self.run_root, self.project_root / "logs"):
            raise ConfigError(f"运行目录必须在项目 logs/ 下: {self.run_root}")
        if not self.controller_source.is_file():
            raise ConfigError(f"控制器源文件不存在: {self.controller_source}")
        if not self.config_path.is_file():
            raise ConfigError(f"配置文件不存在: {self.config_path}")
        if not self.webots_exe.is_file():
            raise ConfigError(f"Webots 可执行文件不存在: {self.webots_exe}")
        if self.timeout_s <= 0 or self.timeout_s > 3600:
            raise ConfigError("timeout_s 必须在 (0, 3600]")

    @classmethod
    def discover(
        cls,
        project_root: str | os.PathLike[str] | None = None,
        environ: Mapping[str, str] | None = None,
    ) -> "ArenaRuntime":
        bridge = BridgeConfig.discover(project_root=project_root, environ=environ)
        root = bridge.project_root
        runtime = cls(
            project_root=root,
            webots_home=bridge.webots_home,
            webots_exe=bridge.webots_exe,
            python_exe=bridge.python_exe,
            localappdata=bridge.localappdata,
            port=bridge.port,
            timeout_s=bridge.timeout_s,
            run_root=root / "logs" / "webots-arena",
            controller_source=root
            / "simulation"
            / "webots"
            / "controllers"
            / "arena_supervisor"
            / "arena_supervisor.py",
            config_path=root
            / "simulation"
            / "webots"
            / "arena"
            / "config"
            / "arena_config.json",
        )
        return runtime

    def environment(
        self,
        run_dir: Path,
        job_id: str,
        *,
        config_sha256: str,
        config_file_sha256: str,
        world_sha256: str,
        semantic_map_sha256: str,
        map_path: Path,
        world_path: Path,
    ) -> dict[str, str]:
        env = dict(os.environ)
        env["WEBOTS_HOME"] = str(self.webots_home)
        env["LOCALAPPDATA"] = str(self.localappdata)
        env["TEMP"] = str(self.localappdata)
        env["TMP"] = str(self.localappdata)
        env["PYTHONIOENCODING"] = "utf-8"
        env["WEBOTS_ARENA_RUN_DIR"] = str(run_dir)
        env["WEBOTS_ARENA_JOB_ID"] = job_id
        env["WEBOTS_ARENA_PROJECT_ROOT"] = str(self.project_root)
        env["WEBOTS_ARENA_CONFIG_SHA256"] = config_sha256
        env["WEBOTS_ARENA_CONFIG_FILE_SHA256"] = config_file_sha256
        env["WEBOTS_ARENA_WORLD_SHA256"] = world_sha256
        env["WEBOTS_ARENA_MAP_SHA256"] = semantic_map_sha256
        env["WEBOTS_ARENA_MAP_PATH"] = str(map_path)
        env["WEBOTS_ARENA_WORLD"] = str(world_path)
        self.localappdata.mkdir(parents=True, exist_ok=True)

        controller_python = self.webots_home / "lib" / "controller" / "python"
        existing_pythonpath = env.get("PYTHONPATH", "")
        parts = [str(controller_python), str(self.project_root)]
        if existing_pythonpath:
            parts.append(existing_pythonpath)
        env["PYTHONPATH"] = os.pathsep.join(parts)
        path_parts = [
            self.webots_home / "msys64" / "mingw64" / "bin",
            self.webots_home / "msys64" / "mingw64" / "bin" / "cpp",
            self.webots_home / "msys64" / "usr" / "bin",
            self.webots_home / "lib" / "controller",
            self.python_exe.parent,
        ]
        existing_path = env.get("PATH", "")
        env["PATH"] = os.pathsep.join(
            [str(part) for part in path_parts] + ([existing_path] if existing_path else [])
        )
        return env

    def command(self, world_path: Path) -> list[str]:
        return [
            str(self.webots_exe),
            f"--port={self.port}",
            "--batch",
            "--mode=fast",
            "--no-rendering",
            "--minimize",
            "--stdout",
            "--stderr",
            str(world_path),
        ]


def _is_within(candidate: Path, root: Path) -> bool:
    try:
        candidate.resolve().relative_to(root.resolve())
        return True
    except ValueError:
        return False


def _process_already_exited(process: Any) -> bool:
    poll = getattr(process, "poll", None)
    if not callable(poll):
        return False
    try:
        return poll() is not None
    except Exception:  # noqa: BLE001
        return False


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"non-finite JSON constant: {value}")


def _iso(epoch: float) -> str:
    return datetime.fromtimestamp(epoch).astimezone().isoformat(timespec="seconds")


class ArenaRunner:
    """Owns one child process and its run directory; never kills other Webots."""

    def __init__(
        self,
        runtime: ArenaRuntime,
        *,
        popen_factory: Callable[..., Any] | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self.runtime = runtime
        self._popen = popen_factory or subprocess.Popen
        self._clock = clock

    def new_run_id(self) -> str:
        return time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]

    def run(
        self,
        config: Mapping[str, Any],
        *,
        seed: int | None = None,
        obstacle_count: int | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        job_id = self.new_run_id()
        run_dir = self.runtime.run_root / job_id
        run_dir.mkdir(parents=True, exist_ok=False)
        artifacts = write_artifacts(
            run_dir,
            config,
            config_path=self.runtime.config_path,
            seed=seed,
            obstacle_count=obstacle_count,
            effective_rel="effective_config.json",
            world_rel="worlds/car_arena.wbt",
            map_rel="semantic_map.json",
            copy_controller=True,
            controller_source=self.runtime.controller_source,
            project_root=self.runtime.project_root,
        )
        env = self.runtime.environment(
            run_dir,
            job_id,
            config_sha256=artifacts.config_sha256,
            config_file_sha256=artifacts.config_file_sha256,
            world_sha256=artifacts.world_sha256,
            semantic_map_sha256=artifacts.semantic_map_sha256,
            map_path=artifacts.map_path,
            world_path=artifacts.world_path,
        )
        cmd = self.runtime.command(artifacts.world_path)
        timeout = self.runtime.timeout_s if timeout_s is None else float(timeout_s)
        if timeout <= 0 or timeout > 3600:
            raise ConfigError("timeout 必须在 (0, 3600]")

        stdout_path = run_dir / "webots_stdout.log"
        stderr_path = run_dir / "webots_stderr.log"
        creationflags = 0
        startupinfo = None
        if os.name == "nt":
            creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
            startupinfo = subprocess.STARTUPINFO()
            startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW
            startupinfo.wShowWindow = 0
        try:
            with open(stdout_path, "wb") as out, open(stderr_path, "wb") as err:
                launch_epoch = self._clock()
                process = self._popen(
                    cmd,
                    cwd=str(self.runtime.project_root),
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=out,
                    stderr=err,
                    creationflags=creationflags,
                    startupinfo=startupinfo,
                )
                try:
                    returncode = process.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    self._terminate(process)
                    return self._finalize(
                        job_id,
                        run_dir,
                        launch_epoch,
                        None,
                        timed_out=True,
                        artifacts=artifacts,
                        timeout_s=timeout,
                        cmd=cmd,
                    )
        except Exception as exc:  # noqa: BLE001 - report launch failure honestly
            launch_epoch = self._clock()
            payload = self._finalize(
                job_id,
                run_dir,
                launch_epoch,
                None,
                launch_error=f"{type(exc).__name__}: {exc}",
                artifacts=artifacts,
                timeout_s=timeout,
                cmd=cmd,
            )
            return payload

        return self._finalize(
            job_id,
            run_dir,
            launch_epoch,
            returncode,
            artifacts=artifacts,
            timeout_s=timeout,
            cmd=cmd,
        )

    def _finalize(
        self,
        job_id: str,
        run_dir: Path,
        launch_epoch: float,
        returncode: int | None,
        *,
        timed_out: bool = False,
        launch_error: str | None = None,
        artifacts: ArtifactSet | None = None,
        timeout_s: float | None = None,
        cmd: list[str] | None = None,
    ) -> dict[str, Any]:
        result: dict[str, Any] | None = None
        error: str | None = None
        category = "ok"
        if timed_out:
            status = "timeout"
            exit_code = EXIT_TIMEOUT
            error = f"Webots 未在 {timeout_s} 秒内退出，已只终止本次子进程"
        elif launch_error is not None:
            status = "launch_failed"
            exit_code = EXIT_FAILED
            error = launch_error
        else:
            result, error, category = self._load_fresh_result(
                job_id, run_dir, launch_epoch, artifacts
            )
            if returncode != 0:
                status = "failed_nonzero_exit"
                exit_code = EXIT_NONZERO
                error = f"Webots 退出码 {returncode}，不把结果当作成功" + (
                    f"；{error}" if error else ""
                )
            elif error is not None:
                status = "stale_or_missing_result"
                exit_code = EXIT_STALE
            elif result is None:
                status = "stale_or_missing_result"
                exit_code = EXIT_STALE
                error = "没有可接受的新鲜 result.json"
            elif result.get("status") != "ok":
                status = "failed"
                exit_code = EXIT_FAILED
                error = "控制器报告失败: " + "; ".join(result.get("errors") or ["未知原因"])
            elif not isinstance(result.get("checks"), dict) or not all(
                bool(value) for value in result["checks"].values()
            ):
                status = "failed"
                exit_code = EXIT_FAILED
                error = "result.checks 存在未通过项"
            else:
                status = "succeeded"
                exit_code = EXIT_OK

        payload = {
            "schema": RUN_META_SCHEMA,
            "job_id": job_id,
            "run_dir": str(run_dir),
            "status": status,
            "exit_code": exit_code,
            "returncode": returncode,
            "timed_out": timed_out,
            "error": error,
            "launch_epoch": round(launch_epoch, 3),
            "finished_epoch": round(self._clock(), 3),
            "timeout_s": timeout_s,
            "result": result,
            "logs": {
                name: _read_text(run_dir / name)[-8000:]
                for name in ("webots_stdout.log", "webots_stderr.log")
            },
        }
        if artifacts is not None:
            payload["artifacts"] = {
                "effective_config": str(artifacts.effective_path),
                "world": str(artifacts.world_path),
                "semantic_map": str(artifacts.map_path),
                "config_sha256": artifacts.config_sha256,
                "config_file_sha256": artifacts.config_file_sha256,
                "world_sha256": artifacts.world_sha256,
                "semantic_map_sha256": artifacts.semantic_map_sha256,
                "seed": artifacts.seed,
                "obstacle_count": artifacts.obstacle_count,
                "command": cmd,
            }
        _dump_json(run_dir / "run_meta.json", payload)
        return payload

    def _load_fresh_result(
        self,
        job_id: str,
        run_dir: Path,
        launch_epoch: float,
        artifacts: ArtifactSet | None,
    ) -> tuple[dict[str, Any] | None, str | None, str]:
        path = run_dir / "result.json"
        if not path.is_file():
            return None, "result.json 未生成", "missing"
        resolved = path.resolve()
        if not _is_within(resolved, run_dir):
            return None, "result.json 真实路径越出本次运行目录", "stale"
        try:
            stat = resolved.stat()
            data = json.loads(_read_text(resolved), parse_constant=_reject_json_constant)
        except (OSError, json.JSONDecodeError, ValueError) as exc:
            return None, f"result.json 不可读: {exc}", "invalid"
        if not isinstance(data, dict):
            return None, "result.json 顶层必须是对象", "invalid"
        if stat.st_mtime < launch_epoch - 2.0:
            return None, "result.json 早于本次启动，视为旧结果", "stale"
        if data.get("job_id") != job_id:
            return None, "result.json 的 job_id 与本次任务不匹配", "stale"
        try:
            declared_run = Path(str(data.get("run_dir", ""))).resolve()
        except OSError:
            declared_run = Path("")
        if declared_run != run_dir.resolve():
            return None, "result.json 的 run_dir 与本次任务不匹配", "stale"
        if data.get("schema") != RESULT_SCHEMA:
            return None, f"result.json schema 非 {RESULT_SCHEMA}", "invalid"
        started = data.get("started_at_unix")
        if not isinstance(started, (int, float)) or isinstance(started, bool):
            return None, "result.json 缺少 started_at_unix", "invalid"
        if float(started) < launch_epoch - 5.0:
            return None, "result.json 的开始时间早于本次任务", "stale"
        if artifacts is not None:
            if data.get("config_sha256") != artifacts.config_sha256:
                return None, "result.json 的 config_sha256 与本次生成不一致", "stale"
            if data.get("config_file_sha256") != artifacts.config_file_sha256:
                return None, "result.json 的 config_file_sha256 与本次生成不一致", "stale"
            if data.get("world_sha256") != artifacts.world_sha256:
                return None, "result.json 的 world_sha256 与本次生成不一致", "stale"
            if data.get("semantic_map_sha256") != artifacts.semantic_map_sha256:
                return None, "result.json 的 semantic_map_sha256 与本次生成不一致", "stale"
        images = data.get("images") or {}
        if not isinstance(images, dict) or len(images) != 2:
            return None, "未同时导出顶视和斜视两张 PNG", "invalid"
        for name in ("top", "oblique"):
            meta = images.get(name)
            if not isinstance(meta, dict):
                return None, f"缺少图像记录: {name}", "invalid"
            image_path = Path(str(meta.get("path", ""))).resolve()
            if not _is_within(image_path, run_dir) or not image_path.is_file():
                return None, f"图像路径缺失或越界: {name}", "invalid"
            actual_size = image_path.stat().st_size
            if actual_size != meta.get("bytes"):
                return None, f"图像大小与记录不一致: {name}", "stale"
            actual_hash = sha256_file(image_path)
            if meta.get("sha256") and actual_hash != meta.get("sha256"):
                return None, f"图像 SHA-256 与记录不一致: {name}", "stale"
        return data, None, "ok"

    @staticmethod
    def _terminate(process: Any) -> None:
        """Terminate only this process (or its own tree); never other Webots."""
        if _process_already_exited(process):
            return
        if os.name == "nt" and isinstance(process, subprocess.Popen) and process.poll() is None:
            pid = getattr(process, "pid", None)
            if isinstance(pid, int):
                try:
                    subprocess.run(
                        ["taskkill", "/PID", str(pid), "/T", "/F"],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=10,
                        check=False,
                    )
                except Exception:  # noqa: BLE001
                    pass
            try:
                process.wait(timeout=10)
            except Exception:  # noqa: BLE001
                pass
            return
        try:
            process.kill()
        except Exception:  # noqa: BLE001
            pass


def run_generate_only(
    config: Mapping[str, Any],
    *,
    config_path: str | os.PathLike[str],
    output_dir: str | os.PathLike[str],
    seed: int | None = None,
    obstacle_count: int | None = None,
    project_root: str | os.PathLike[str] | None = None,
) -> ArtifactSet:
    """Generate the GUI world and semantic map without starting Webots."""
    dest = Path(output_dir).resolve()
    return write_artifacts(
        dest,
        config,
        config_path=config_path,
        seed=seed,
        obstacle_count=obstacle_count,
        effective_rel="arena/effective_config.json",
        world_rel="worlds/car_arena.wbt",
        map_rel="arena/semantic_map.json",
        copy_controller=False,
        project_root=project_root,
    )
