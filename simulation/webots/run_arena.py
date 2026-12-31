"""Independent command-line entry point for the 2027 arena scene.

This is intentionally separate from the smoke world and the smoke MCP
whitelist.  It does not start the MCP server and does not accept arbitrary
executables, worlds or shell commands.

Examples (from the project root):
    .\\.local\\webots-python\\Scripts\\python.exe simulation\\webots\\run_arena.py --generate-only
    .\\.local\\webots-python\\Scripts\\python.exe simulation\\webots\\run_arena.py --seed 20271016
    .\\.local\\webots-python\\Scripts\\python.exe simulation\\webots\\run_arena.py --generate-only --seed 7 --obstacle-count 0

Exit codes:
    0 success (or generation-only success)
    1 configuration/generation/other failure
    2 Webots timeout (only this child process is terminated)
    3 Webots non-zero exit
    4 missing, stale or mismatched result
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from simulation.webots.arena.model import ConfigError, load_config
from simulation.webots.arena.runner import (
    EXIT_FAILED,
    ArenaRunner,
    ArenaRuntime,
    BridgeConfigError,
    run_generate_only,
)
from simulation.webots.arena.layout import LayoutError


def _print_json(payload: dict) -> None:
    print(json.dumps(payload, ensure_ascii=False, indent=2, default=str))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate and/or run the self-contained 2027 arena scene."
    )
    parser.add_argument(
        "--generate-only",
        action="store_true",
        help="Only regenerate worlds/car_arena.wbt and arena/semantic_map.json; do not start Webots.",
    )
    parser.add_argument("--seed", type=int, default=None, help="Obstacle sampling seed.")
    parser.add_argument(
        "--obstacle-count", type=int, default=None, help="Requested black obstacle count (0-64)."
    )
    parser.add_argument(
        "--timeout", type=float, default=None, help="Wall-clock timeout in seconds for the run."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Generation destination (default: simulation/webots).",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Arena configuration JSON (default: simulation/webots/arena/config/arena_config.json).",
    )
    args = parser.parse_args(argv)

    config_path = (
        args.config.resolve()
        if args.config is not None
        else PROJECT_ROOT
        / "simulation"
        / "webots"
        / "arena"
        / "config"
        / "arena_config.json"
    )
    try:
        config = load_config(
            config_path, project_root=PROJECT_ROOT, verify_rule_hash=True
        )
    except ConfigError as exc:
        print(f"CONFIG_ERROR: {exc}", file=sys.stderr)
        return EXIT_FAILED

    if args.generate_only:
        output_dir = (
            args.output_dir.resolve()
            if args.output_dir is not None
            else PROJECT_ROOT / "simulation" / "webots"
        )
        try:
            artifacts = run_generate_only(
                config,
                config_path=config_path,
                output_dir=output_dir,
                seed=args.seed,
                obstacle_count=args.obstacle_count,
                project_root=PROJECT_ROOT,
            )
        except (ConfigError, LayoutError, OSError) as exc:
            print(f"GENERATION_ERROR: {exc}", file=sys.stderr)
            return EXIT_FAILED
        _print_json(
            {
                "status": "generated",
                "exit_code": 0,
                "world": str(artifacts.world_path),
                "semantic_map": str(artifacts.map_path),
                "effective_config": str(artifacts.effective_path),
                "config_sha256": artifacts.config_sha256,
                "config_file_sha256": artifacts.config_file_sha256,
                "world_sha256": artifacts.world_sha256,
                "semantic_map_sha256": artifacts.semantic_map_sha256,
                "seed": artifacts.seed,
                "obstacle_count": artifacts.obstacle_count,
            }
        )
        return 0

    try:
        runtime = ArenaRuntime.discover(project_root=PROJECT_ROOT)
        if args.timeout is not None:
            runtime.timeout_s = float(args.timeout)
        runner = ArenaRunner(runtime)
        payload = runner.run(
            config,
            seed=args.seed,
            obstacle_count=args.obstacle_count,
            timeout_s=args.timeout,
        )
    except (ConfigError, LayoutError, BridgeConfigError, OSError) as exc:
        print(f"RUN_ERROR: {exc}", file=sys.stderr)
        return EXIT_FAILED
    except Exception as exc:  # noqa: BLE001 - preserve an honest failure code
        print(f"RUN_ERROR: {type(exc).__name__}: {exc}", file=sys.stderr)
        return EXIT_FAILED

    print(f"JOB_ID={payload.get('job_id')}")
    print(f"RUN_DIR={payload.get('run_dir')}")
    _print_json(payload)
    return int(payload.get("exit_code", EXIT_FAILED))


if __name__ == "__main__":
    raise SystemExit(main())
