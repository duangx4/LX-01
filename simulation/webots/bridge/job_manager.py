"""Webots smoke job manager (no MCP dependency).

只负责发现 Webots、校验固定路径、启动本项目世界并管理有限任务状态。
MCP 服务器是这一层的薄包装；单元测试直接覆盖本模块。
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Mapping

BRIDGE_SCHEMA = "webots_bridge/v1"
RESULT_SCHEMA = "car_smoke_result/v1"
DEFAULT_PORT = 18349
DEFAULT_TIMEOUT_S = 240.0
WORLD_RELATIVE = Path("simulation") / "webots" / "worlds" / "car_smoke.wbt"

TERMINAL_STATES = {"succeeded", "failed", "timeout", "stopped"}


class BridgeConfigError(RuntimeError):
    """配置或路径不满足白名单约束。"""


def _is_within(candidate: Path, root: Path) -> bool:
    try:
        candidate.relative_to(root)
        return True
    except ValueError:
        return False


def default_project_root() -> Path:
    # simulation/webots/bridge/job_manager.py -> 项目根目录
    return Path(__file__).resolve().parents[3]


def _resolve(path: str | os.PathLike[str]) -> Path:
    """展开为规范绝对路径，并解析 symlink/junction，避免用链接绕过目录白名单。"""
    expanded = os.path.abspath(os.path.expanduser(os.fspath(path)))
    return Path(os.path.realpath(expanded))


ALLOWED_EXE_NAMES = {"webots-bin.exe", "webots.exe"}


@dataclass
class BridgeConfig:
    project_root: Path
    webots_home: Path
    webots_exe: Path
    python_exe: Path
    world_path: Path
    run_root: Path
    localappdata: Path
    port: int = DEFAULT_PORT
    timeout_s: float = DEFAULT_TIMEOUT_S

    def __post_init__(self) -> None:
        self.project_root = _resolve(self.project_root)
        self.webots_home = _resolve(self.webots_home)
        self.webots_exe = _resolve(self.webots_exe)
        self.python_exe = _resolve(self.python_exe)
        self.world_path = _resolve(self.world_path)
        self.run_root = _resolve(self.run_root)
        self.localappdata = _resolve(self.localappdata)

        if not _is_allowed_install_root(self.webots_home, self.project_root):
            raise BridgeConfigError(
                f"Webots 安装目录不在允许范围: {self.webots_home}"
            )
        if self.webots_exe.name.lower() not in ALLOWED_EXE_NAMES:
            raise BridgeConfigError(
                f"只允许启动 Webots 主程序，拒绝: {self.webots_exe.name}"
            )
        if not _is_within(self.webots_exe, self.webots_home):
            raise BridgeConfigError(
                f"Webots 可执行文件不在安装目录内: {self.webots_exe}"
            )
        if self.webots_exe.suffix.lower() != ".exe" or not self.webots_exe.is_file():
            raise BridgeConfigError(f"Webots 可执行文件不存在: {self.webots_exe}")
        validate_world_path(self.world_path, self.project_root)
        if not _is_within(self.run_root, self.project_root / "logs"):
            raise BridgeConfigError(f"运行目录必须在 logs/ 下: {self.run_root}")
        if not model_root(self.webots_home).is_dir():
            raise BridgeConfigError(f"缺少 Webots 资源目录: {self.webots_home}")
        if self.port <= 1024 or self.port > 65535:
            raise BridgeConfigError(f"端口不合法: {self.port}")
        if self.timeout_s <= 0:
            raise BridgeConfigError(f"超时必须为正数: {self.timeout_s}")

    @classmethod
    def discover(
        cls,
        project_root: str | os.PathLike[str] | None = None,
        environ: Mapping[str, str] | None = None,
    ) -> "BridgeConfig":
        env = dict(os.environ if environ is None else environ)
        root = _resolve(project_root or env.get("WEBOTS_PROJECT_ROOT") or default_project_root())

        homes: list[Path] = []
        explicit_exe = env.get("WEBOTS_EXE", "").strip()
        if explicit_exe:
            exe = _resolve(explicit_exe)
            homes.append(exe.parent.parent.parent.parent)
        if env.get("WEBOTS_HOME", "").strip():
            homes.append(_resolve(env["WEBOTS_HOME"]))
        homes.append(root / ".local" / "Webots")
        local_appdata = env.get("LOCALAPPDATA", "").strip()
        if local_appdata:
            homes.append(_resolve(local_appdata) / "Programs" / "Webots")

        tried: list[str] = []
        for home in homes:
            for relative in (
                Path("msys64") / "mingw64" / "bin" / "webots-bin.exe",
                Path("msys64") / "mingw64" / "bin" / "webots.exe",
                Path("webots-bin.exe"),
                Path("webots.exe"),
            ):
                candidate = home / relative
                tried.append(str(candidate))
                if candidate.is_file():
                    webots_home = _infer_home(candidate)
                    python_exe = _resolve(
                        env.get("WEBOTS_PYTHON", "").strip()
                        or root / ".local" / "webots-python" / "Scripts" / "python.exe"
                    )
                    if not python_exe.is_file():
                        python_exe = Path(sys.executable)
                    temp_root = _resolve(
                        env.get("WEBOTS_SANDBOX_LOCALAPPDATA", "").strip()
                        or root / ".local" / "webots-setup" / "temp"
                    )
                    return cls(
                        project_root=root,
                        webots_home=webots_home,
                        webots_exe=candidate,
                        python_exe=python_exe,
                        world_path=root / WORLD_RELATIVE,
                        run_root=root / "logs" / "webots",
                        localappdata=temp_root,
                        port=int(env.get("WEBOTS_PORT", DEFAULT_PORT)),
                        timeout_s=float(env.get("WEBOTS_TIMEOUT_S", DEFAULT_TIMEOUT_S)),
                    )

        raise BridgeConfigError(
            "未发现 Webots 可执行文件。请设置 WEBOTS_HOME 或 WEBOTS_EXE。已尝试: "
            + "; ".join(tried)
        )

    def environment(self, run_dir: Path, job_id: str) -> dict[str, str]:
        env = dict(os.environ)
        env["WEBOTS_HOME"] = str(self.webots_home)
        env["LOCALAPPDATA"] = str(self.localappdata)
        env["TEMP"] = str(self.localappdata)
        env["TMP"] = str(self.localappdata)
        env["WEBOTS_SMOKE_RUN_DIR"] = str(run_dir)
        env["WEBOTS_SMOKE_JOB_ID"] = job_id
        env["WEBOTS_SMOKE_PYTHON"] = str(self.python_exe)
        env["PYTHONIOENCODING"] = "utf-8"
        controller_python = self.webots_home / "lib" / "controller" / "python"
        existing_pythonpath = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = (
            str(controller_python)
            if not existing_pythonpath
            else str(controller_python) + os.pathsep + existing_pythonpath
        )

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

    def command(self, run_dir: Path) -> list[str]:
        """固定参数；不拼接 shell 字符串，含空格路径按单个 argv 传递。"""
        return [
            str(self.webots_exe),
            f"--port={self.port}",
            "--batch",
            "--mode=fast",
            "--no-rendering",
            "--minimize",
            "--stdout",
            "--stderr",
            str(self.world_path),
        ]


def model_root(webots_home: Path) -> Path:
    return webots_home / "resources"


def _infer_home(exe: Path) -> Path:
    # .../msys64/mingw64/bin/webots-bin.exe -> 安装根目录
    for parent in exe.parents:
        if (parent / "resources" / "version.txt").is_file():
            return parent
    return exe.parents[2] if len(exe.parents) >= 3 else exe.parent


def validate_world_path(world_path: Path, project_root: Path) -> Path:
    """只允许本项目固定的冒烟世界文件，且解析后的真实路径必须精确匹配。"""
    resolved = _resolve(world_path)
    expected = _resolve(
        _resolve(project_root) / "simulation" / "webots" / "worlds" / "car_smoke.wbt"
    )
    if resolved != expected:
        raise BridgeConfigError(
            f"只允许固定的本项目世界文件 {expected}，拒绝: {resolved}"
        )
    if not resolved.is_file():
        raise BridgeConfigError(f"世界文件不存在: {resolved}")
    return resolved


def _is_allowed_install_root(webots_home: Path, project_root: Path) -> bool:
    """允许项目内 .local/Webots，或按用户目录安装的 Programs/Webots。"""
    if _is_within(webots_home, project_root):
        return True
    parts = [part.lower() for part in webots_home.parts]
    for index in range(len(parts) - 1):
        if parts[index] == "programs" and parts[index + 1] == "webots":
            return True
    return False


@dataclass
class Job:
    job_id: str
    run_dir: Path
    world_path: Path
    status: str = "queued"
    created_at: float = field(default_factory=time.time)
    launch_epoch: float | None = None
    started_at: str = ""
    finished_at: str = ""
    returncode: int | None = None
    error: str | None = None
    result: dict[str, Any] | None = None
    process: Any = None

    def public(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "job_id": self.job_id,
            "status": self.status,
            "created_at": _iso(self.created_at),
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "returncode": self.returncode,
            "run_dir": str(self.run_dir),
            "world": str(self.world_path),
            "error": self.error,
            "has_result": self.result is not None,
            "finished": self.status in TERMINAL_STATES,
        }
        if self.result is not None:
            payload["result_status"] = self.result.get("status")
            payload["checks"] = self.result.get("checks")
            payload["images"] = self.result.get("images")
        return payload


def _iso(epoch: float) -> str:
    return datetime.fromtimestamp(epoch).astimezone().isoformat(timespec="seconds")


class JobManager:
    """单活动任务的 Webots 任务管理器。"""

    def __init__(
        self,
        config: BridgeConfig,
        popen_factory: Callable[..., Any] | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self.config = config
        self._popen = popen_factory or subprocess.Popen
        self._clock = clock
        self._lock = threading.Lock()
        self._jobs: dict[str, Job] = {}
        self._active: Job | None = None
        self._thread: threading.Thread | None = None

    # ---- 查询 ----

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            active = self._active
            return {
                "schema": BRIDGE_SCHEMA,
                "bridge": {
                    "project_root": str(self.config.project_root),
                    "world": str(self.config.world_path),
                    "run_root": str(self.config.run_root),
                    "port": self.config.port,
                    "timeout_s": self.config.timeout_s,
                    "protocol": "stdio",
                },
                "webots": {
                    "home": str(self.config.webots_home),
                    "executable": str(self.config.webots_exe),
                    "exists": self.config.webots_exe.is_file(),
                    "version_file": _read_text(self.config.webots_home / "resources" / "version.txt"),
                },
                "active_job": active.public() if active else None,
                "jobs": [job.public() for job in self._jobs.values()],
                "notes": [
                    "仅启动本项目 simulation/webots/worlds/car_smoke.wbt",
                    "不提供任意 shell/eval，不接受调用方给出的可执行文件或世界路径",
                    "结果必须由本次任务新写入 result.json 且 job_id 匹配，否则判为失败",
                ],
            }

    def get_result(self, job_id: str) -> dict[str, Any]:
        job = self._jobs.get(job_id)
        if job is None:
            return {
                "schema": BRIDGE_SCHEMA,
                "job_id": job_id,
                "status": "unknown",
                "found": False,
                "error": "未知 job_id；仅接受本进程创建的运行",
            }
        payload = job.public()
        payload["found"] = True
        payload["logs"] = self._logs(job)
        if job.result is not None:
            payload["result"] = job.result
        return payload

    def _logs(self, job: Job) -> dict[str, str]:
        logs: dict[str, str] = {}
        for name in ("webots_stdout.log", "webots_stderr.log"):
            path = job.run_dir / name
            if path.is_file():
                logs[name] = _read_text(path)[-8000:]
        return logs

    # ---- 任务 ----

    def run_smoke(self) -> dict[str, Any]:
        with self._lock:
            if self._active is not None and self._active.status == "running":
                return {
                    "accepted": False,
                    "error": "已有任务在运行",
                    "job_id": self._active.job_id,
                    "status": self._active.status,
                }
            job_id = time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
            run_dir = self.config.run_root / job_id
            run_dir.mkdir(parents=True, exist_ok=True)
            job = Job(job_id=job_id, run_dir=run_dir, world_path=self.config.world_path)
            self._jobs[job_id] = job
            self._active = job
            job.status = "running"
            job.started_at = _iso(self._clock())
            self._thread = threading.Thread(
                target=self._execute, args=(job,), name=f"webots-{job_id}", daemon=True
            )
            self._thread.start()
        return {
            "accepted": True,
            "job_id": job_id,
            "status": "running",
            "run_dir": str(run_dir),
            "poll": "调用 get_result(job_id)，完成前返回 running",
        }

    def _execute(self, job: Job) -> None:
        error: str | None = None
        returncode: int | None = None
        try:
            stdout_path = job.run_dir / "webots_stdout.log"
            stderr_path = job.run_dir / "webots_stderr.log"
            env = self.config.environment(job.run_dir, job.job_id)
            cmd = self.config.command(job.run_dir)
            creationflags = 0
            startupinfo = None
            if os.name == "nt":
                creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
                startupinfo = subprocess.STARTUPINFO()
                startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW
                startupinfo.wShowWindow = 0  # SW_HIDE
            with open(stdout_path, "wb") as out, open(stderr_path, "wb") as err:
                job.launch_epoch = self._clock()
                process = self._popen(
                    cmd,
                    cwd=str(self.config.project_root),
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=out,
                    stderr=err,
                    creationflags=creationflags,
                    startupinfo=startupinfo,
                )
                job.process = process
                try:
                    returncode = process.wait(timeout=self.config.timeout_s)
                except subprocess.TimeoutExpired:
                    self._terminate(process)
                    job.status = "timeout"
                    job.error = f"超过 {self.config.timeout_s} 秒未退出，已终止进程"
        except Exception as exc:  # noqa: BLE001 - 如实上报启动失败
            job.status = "failed"
            job.error = f"{type(exc).__name__}: {exc}"
            job.finished_at = _iso(self._clock())
            job.returncode = returncode
            return

        job.returncode = returncode
        if job.status == "timeout":
            job.finished_at = _iso(self._clock())
            return
        # stop_job 已把状态改为 stopped：保持停止结论，不覆盖为失败
        if job.status == "stopped":
            job.finished_at = job.finished_at or _iso(self._clock())
            return

        result, freshness_error = self._load_fresh_result(job)
        job.result = result
        if result is None:
            job.status = "failed"
            job.error = freshness_error or "未生成 result.json"
        elif result.get("status") != "ok":
            job.status = "failed"
            job.error = "仿真报告失败: " + "; ".join(result.get("errors") or ["未知原因"])
        elif returncode != 0:
            job.status = "failed"
            job.error = f"Webots 退出码 {returncode} 与结果不一致"
        else:
            job.status = "succeeded"
        job.finished_at = _iso(self._clock())
        if error:
            job.error = error

    def _load_fresh_result(self, job: Job) -> tuple[dict[str, Any] | None, str | None]:
        path = job.run_dir / "result.json"
        if not path.is_file():
            return None, "result.json 未生成"
        resolved_result = _resolve(path)
        if not _is_within(resolved_result, _resolve(job.run_dir)):
            return None, "result.json 真实路径越出本次运行目录"
        try:
            stat = resolved_result.stat()
            data = json.loads(_read_text(resolved_result))
        except (OSError, json.JSONDecodeError) as exc:
            return None, f"result.json 不可读: {exc}"
        launch = job.launch_epoch or job.created_at
        # 1) 文件必须不早于本次启动（留 2 秒文件系统时间粒度余量）
        if stat.st_mtime < launch - 2:
            return None, "result.json 早于本次启动，视为旧结果"
        # 2) 内容必须声明本次 job_id 与运行目录
        if data.get("job_id") != job.job_id:
            return None, "result.json 的 job_id 与本次任务不匹配"
        if _resolve(data.get("run_dir", "")) != job.run_dir:
            return None, "result.json 的 run_dir 与本次任务不匹配"
        # 3) 控制器记录的开始时间也必须落在本次任务
        started = data.get("started_at_unix")
        if not isinstance(started, (int, float)) or started < launch - 5:
            return None, "result.json 的开始时间早于本次任务"
        if data.get("schema") != RESULT_SCHEMA:
            return None, f"result.json schema 非 {RESULT_SCHEMA}"
        # 4) 图像文件必须真实存在且大小一致
        images = data.get("images") or {}
        if len(images) != 2:
            return None, "未同时导出两路相机图像"
        for name, meta in images.items():
            image_path = _resolve(meta.get("path", ""))
            if not _is_within(image_path, job.run_dir) or not image_path.is_file():
                return None, f"图像路径缺失或越界: {name}"
            if image_path.stat().st_size != meta.get("bytes"):
                return None, f"图像大小与记录不一致: {name}"
        return data, None

    # ---- 关闭 ----

    def shutdown(self) -> dict[str, Any]:
        """MCP 关闭时只清理本进程仍在运行的活动任务；已完成任务不碰。"""
        with self._lock:
            active = self._active
            was_running = active is not None and active.status not in TERMINAL_STATES
            process = active.process if (active is not None and was_running) else None
            if was_running:
                active.status = "stopped"
                active.error = "桥接关闭，清理本次任务"
                active.finished_at = _iso(self._clock())
            thread = self._thread
        cleaned = False
        if process is not None:
            cleaned = not _process_already_exited(process)
            if cleaned:
                self._terminate(process)
        if thread is not None and thread.is_alive():
            thread.join(timeout=10)
        return {
            "shutdown": True,
            "job_id": active.job_id if active is not None else None,
            "status": active.status if active is not None else None,
            "was_running": was_running,
            "terminated_process": cleaned,
        }

    # ---- 停止 ----

    def stop_job(self, job_id: str | None = None) -> dict[str, Any]:
        with self._lock:
            job = self._jobs.get(job_id) if job_id else self._active
            if job is None:
                return {"stopped": False, "error": "没有匹配的任务"}
            if job.status in TERMINAL_STATES:
                return {"stopped": False, "job_id": job.job_id, "status": job.status}
            process = job.process
            if process is None:
                return {
                    "stopped": False,
                    "job_id": job.job_id,
                    "status": job.status,
                    "error": "进程尚未启动完成",
                }
            # 先落状态再杀进程，避免工作线程把停止竞态写成 failed
            job.status = "stopped"
            job.error = "调用方请求停止"
            job.finished_at = _iso(self._clock())
        self._terminate(process)
        return {"stopped": True, "job_id": job.job_id, "status": "stopped"}

    @staticmethod
    def _terminate(process: Any) -> None:
        """只清理仍在运行的进程：先查 poll()，未退出才做 taskkill 树并 wait。"""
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
                except Exception:  # noqa: BLE001 - 尽力终止子进程树
                    pass
            try:
                process.wait(timeout=10)
            except Exception:  # noqa: BLE001 - 已退出或超时
                pass
            return
        # 非真实 Popen（测试替身）：只有显式声明未退出时才调用 kill
        try:
            process.kill()
        except Exception:  # noqa: BLE001 - 已退出时忽略
            pass


def _process_already_exited(process: Any) -> bool:
    poll = getattr(process, "poll", None)
    if not callable(poll):
        return False
    try:
        return poll() is not None
    except Exception:  # noqa: BLE001 - poll 不可用时按未知处理
        return False


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
