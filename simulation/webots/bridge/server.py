"""最小的 Webots 冒烟 MCP 服务器（官方 Python mcp SDK，FastMCP，stdio）。

stdout 仅用于 MCP 协议；所有日志写 stderr。
只暴露 4 个工具，不提供任意 shell/eval，不接受调用方给出的可执行文件或世界路径。
"""

from __future__ import annotations

import logging
import os
import signal
import sys
from contextlib import asynccontextmanager
from pathlib import Path

from mcp.server.fastmcp import FastMCP

# 允许以 `python -m bridge.server` 或直接脚本方式启动。
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from bridge.job_manager import BridgeConfig, BridgeConfigError, JobManager  # noqa: E402
else:
    from .job_manager import BridgeConfig, BridgeConfigError, JobManager  # noqa: E402

logging.basicConfig(
    level=logging.INFO,
    stream=sys.stderr,
    format="%(asctime)s %(levelname)s %(name)s: %(message)s",
)
LOGGER = logging.getLogger("webots_bridge")

_config_error: str | None = None
_manager: JobManager | None = None
try:
    _config = BridgeConfig.discover()
    _manager = JobManager(_config)
    LOGGER.info("Webots smoke bridge ready: %s", _config.world_path)
except BridgeConfigError as exc:
    _config_error = str(exc)
    LOGGER.error("Webots bridge 配置失败: %s", exc)


def _cleanup(*_args: object) -> None:
    """只清理本进程创建的活动任务，绝不按名字杀其他 Webots 进程。"""
    manager = _manager
    if manager is not None:
        try:
            info = manager.shutdown()
            LOGGER.info("bridge shutdown cleanup: %s", info)
        except Exception as exc:  # noqa: BLE001 - 关闭阶段记录即可
            LOGGER.error("bridge shutdown cleanup failed: %s", exc)


@asynccontextmanager
async def _lifespan(_server: FastMCP):
    previous = {}

    def _handler(signum, frame):  # noqa: ANN001 - signal 回调签名固定
        _cleanup()
        raise SystemExit(0)

    for name in ("SIGINT", "SIGTERM"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            previous[sig] = signal.signal(sig, _handler)
        except (ValueError, OSError):
            pass
    try:
        yield {}
    finally:
        for sig, handler in previous.items():
            try:
                signal.signal(sig, handler)
            except (ValueError, OSError):
                pass
        _cleanup()


mcp = FastMCP(
    "car-webots-smoke",
    instructions=(
        "本项目 Webots R2025a 冒烟桥接。只运行 simulation/webots/worlds/car_smoke.wbt，"
        "不执行任意命令。run_smoke 立即返回 job_id，随后用 get_result 轮询。"
        "结果为简化场景的传感器采样，不是 D500/真实麦轮/二维码识别验收。"
    ),
    lifespan=_lifespan,
)


def _require_manager() -> JobManager:
    if _manager is None:
        raise RuntimeError(f"Webots 桥接未就绪: {_config_error or '未知配置错误'}")
    return _manager


@mcp.tool()
def get_status() -> dict:
    """返回桥接/Webots 配置与当前任务状态，不启动仿真。"""
    manager = _manager
    if manager is None:
        return {
            "schema": "webots_bridge/v1",
            "ready": False,
            "error": _config_error or "未知配置错误",
        }
    payload = manager.get_status()
    payload["ready"] = True
    return payload


@mcp.tool()
def run_smoke() -> dict:
    """后台启动本项目世界的有界冒烟任务，立即返回 job_id。"""
    return _require_manager().run_smoke()


@mcp.tool()
def get_result(job_id: str) -> dict:
    """按 job_id 查询任务状态；完成时返回本次新生成的真实采样结果。"""
    return _require_manager().get_result(job_id)


@mcp.tool()
def stop_job(job_id: str = "") -> dict:
    """停止指定任务（空字符串表示当前活动任务）。"""
    return _require_manager().stop_job(job_id or None)


def main() -> None:
    mcp.run(transport="stdio")


if __name__ == "__main__":
    main()
