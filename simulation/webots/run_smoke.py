"""无交互验收入口：启动 Webots 冒烟任务并等待结果。

用途：不经过 MCP 也能在 PowerShell/CI 中完成一次有界验收。
不提供任意命令执行；只运行本项目世界。

用法（Windows，项目根目录）：
    .\\.local\\webots-python\\Scripts\\python.exe simulation\\webots\\run_smoke.py
退出码：0 = 成功（全部 checks 为真），1 = 失败/超时/安装缺失。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from simulation.webots.bridge.job_manager import (
        BridgeConfig,
        BridgeConfigError,
        JobManager,
    )
else:
    from .bridge.job_manager import BridgeConfig, BridgeConfigError, JobManager


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="运行本项目 Webots 冒烟世界并等待结果")
    parser.add_argument("--timeout", type=float, default=None, help="总等待秒数（默认取桥接配置）")
    parser.add_argument("--poll", type=float, default=1.0, help="轮询间隔秒数")
    args = parser.parse_args(argv)

    try:
        config = BridgeConfig.discover()
    except BridgeConfigError as exc:
        print(f"CONFIG_ERROR: {exc}", file=sys.stderr)
        return 1

    manager = JobManager(config)
    launched = manager.run_smoke()
    job_id = launched.get("job_id")
    print(f"JOB_ID={job_id}", flush=True)
    print(f"RUN_DIR={launched.get('run_dir')}", flush=True)

    deadline = time.time() + (args.timeout or config.timeout_s)
    payload = {}
    while time.time() < deadline:
        payload = manager.get_result(job_id)
        if payload.get("finished"):
            break
        time.sleep(max(0.2, args.poll))
    else:
        manager.stop_job(job_id)
        payload = manager.get_result(job_id)
        print("TIMEOUT: 任务未在期限内完成，已请求停止", file=sys.stderr)

    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0 if payload.get("status") == "succeeded" else 1


if __name__ == "__main__":
    raise SystemExit(main())
