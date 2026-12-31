"""Run a bounded deterministic competition-task regression matrix.

This is deliberately a thin orchestration layer around ``run_mecanum.run``.
It keeps each Webots job independent, records the generated task code and
replays the captured Pi/F405 bridge log after every successful run.  The
matrix is useful for catching task-order regressions without claiming that
the ideal Webots model is hardware validation.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simulation.webots.mecanum.bridge_replay import replay_log
from simulation.webots.mecanum.task_plan import random_competition_task
from simulation.webots.run_mecanum import run


def _one(seed: int, *, timeout: float, referee_time_limit: float | None) -> dict:
    task_code = random_competition_task(seed)
    try:
        meta = run(
            timeout=timeout,
            handling=True,
            items=3,
            batches=2,
            task_code=task_code,
            task_seed=seed,
            referee_time_limit_s=referee_time_limit,
        )
    except Exception as exc:  # keep the matrix moving and preserve the failure
        return {
            "seed": seed,
            "task_code": task_code,
            "status": "runner_error",
            "error": repr(exc),
        }

    result = meta.get("result") or {}
    trial = (result.get("trials") or [{}])[0]
    bridge = trial.get("bridge") or {}
    referee = trial.get("referee") or {}
    timing = trial.get("timing") or {}
    replay = None
    capture = meta.get("run_dir") and Path(meta["run_dir"]) / "bridge_frames.jsonl"
    if capture and capture.is_file():
        replay = replay_log(capture)
        replay = replay.get("stats", {})
    return {
        "seed": seed,
        "task_code": task_code,
        "job_id": meta.get("job_id"),
        "status": meta.get("status"),
        "task_ok": result.get("status") == "ok" and trial.get("ok") is True,
        "referee_passed": referee.get("passed") is True,
        "simulation_time_s": timing.get("total_time_s"),
        "event_count": timing.get("event_count"),
        "bridge": {
            "accepted": bridge.get("accepted"),
            "dropped": bridge.get("dropped"),
            "stale": bridge.get("stale"),
            "duplicate": bridge.get("duplicate"),
            "crc_errors": bridge.get("crc_errors"),
        },
        "bridge_replay": replay,
        "run_dir": meta.get("run_dir"),
    }


def run_matrix(seeds: list[int], *, timeout: float = 600.0,
               referee_time_limit: float | None = 1400.0) -> dict:
    """Run all requested seeds and return a machine-readable summary."""
    rows = [_one(seed, timeout=timeout, referee_time_limit=referee_time_limit)
            for seed in seeds]
    passed = [row for row in rows if (
        row.get("status") == "succeeded"
        and row.get("task_ok")
        and row.get("referee_passed")
        and row.get("bridge", {}).get("dropped") == 0
        and row.get("bridge", {}).get("stale") == 0
        and row.get("bridge", {}).get("duplicate") == 0
        and row.get("bridge", {}).get("crc_errors") == 0
        and row.get("bridge_replay") == row.get("bridge")
    )]
    return {
        "schema": "webots_seed_matrix/v1",
        "seeds": seeds,
        "requested": len(rows),
        "passed": len(passed),
        "failed": len(rows) - len(passed),
        "all_passed": len(rows) > 0 and len(passed) == len(rows),
        "rows": rows,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, required=True,
                        help="deterministic task seeds to run")
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--referee-time-limit", type=float, default=1400.0)
    parser.add_argument("--output", type=Path,
                        help="write the summary JSON to this path")
    args = parser.parse_args(argv)
    if len(set(args.seeds)) != len(args.seeds):
        parser.error("seeds must be unique")
    summary = run_matrix(args.seeds, timeout=args.timeout,
                         referee_time_limit=args.referee_time_limit)
    rendered = json.dumps(summary, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered, end="")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
