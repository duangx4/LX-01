"""Attribute a mobile-cycle run's 4 ms trace to control phases and stage groups.

The archived timing tables in tests/records were produced by hand. This module
makes the split reproducible from the run directory itself, so a faster profile
can be compared against the saved baseline instead of re-deriving numbers.

    python -m simulation.webots.mecanum.lx01_phase_timing <run_dir>
    python -m simulation.webots.mecanum.lx01_phase_timing <run_dir> --json out.json
    python -m simulation.webots.mecanum.lx01_phase_timing <new> --compare <baseline>

Only mobile_trace.jsonl is read; nothing is written unless --json is given.
"""
import argparse
import collections
import json
import re
import sys
from pathlib import Path

GROUPS = (
    ("A tray index", lambda p: p in ("index_tray", "clear_tray")),
    ("B disc wait", lambda p: p == "watch_disc"),
    ("C store", lambda p: p.startswith("tray_")),
    ("D raw pickup", lambda p: p.startswith("raw_")),
    ("E rough place", lambda p: re.match(r"^b[12]_rough_place", p)),
    ("F rough recover", lambda p: re.match(r"^b[12]_rough_recover", p)),
    ("G rough drive", lambda p: re.match(r"^b[12]_rough", p) or p.startswith("roughing_")),
    ("H staging/stack", lambda p: p.startswith("staging") or p.startswith("stack")),
    ("I parked lidar", lambda p: p.endswith("_lidar") or p == "station_lidar"),
    ("J station scan", lambda p: p.endswith("_scan")),
    ("K qr/depart", lambda p: p.startswith("qr") or p.startswith("depart")),
    ("L return", lambda p: p.startswith(("return", "garage", "travel"))),
    ("M other", None),
)


def group_of(phase):
    for name, test in GROUPS:
        if test is None or test(phase):
            return name
    return "M other"


def read_trace(run_dir):
    path = Path(run_dir) / "mobile_trace.jsonl"
    if not path.is_file():
        raise SystemExit(f"missing {path}")
    phases, groups = collections.Counter(), collections.Counter()
    previous = None
    with path.open(encoding="utf8") as handle:
        for line in handle:
            row = json.loads(line)
            now, phase = row["t"], row.get("phase", "?")
            if previous is not None:
                duration = now - previous[0]
                phases[previous[1]] += duration
                groups[group_of(previous[1])] += duration
            previous = (now, phase)
    if previous is None:
        raise SystemExit(f"empty trace in {path}")
    return previous[0], phases, groups


def summarize(run_dir):
    elapsed, phases, groups = read_trace(run_dir)
    return {"run_dir": str(run_dir), "elapsed_s": elapsed,
            "phases": dict(phases.most_common()), "groups": dict(sorted(groups.items()))}


def print_table(title, rows, key, total):
    print(title)
    print(f'{"":22s} {key:>9s} {"share":>7s}')
    for name, seconds in rows:
        print(f"{name:22s} {seconds:9.2f} {100*seconds/total:6.1f}%")
    print(f'{"TOTAL":22s} {total:9.2f}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--compare", type=Path, help="baseline run directory")
    parser.add_argument("--json", type=Path, help="write the summary here")
    parser.add_argument("--top", type=int, default=0, help="limit phase rows")
    args = parser.parse_args(argv)

    current = summarize(args.run_dir)
    total = current["elapsed_s"]
    print(f'run {current["run_dir"]}')
    print(f"elapsed_s {total:.3f}")
    rows = list(current["groups"].items())
    print_table("by stage group", rows, "seconds", total)
    phases = list(current["phases"].items())
    if args.top:
        phases = phases[:args.top]
    print()
    print_table("by phase", phases, "seconds", total)

    if args.compare:
        base = summarize(args.compare)
        if abs(base["elapsed_s"] - total) > 5e-3:
            print()
            print(f'baseline {base["run_dir"]}: {base["elapsed_s"]:.3f} s'
                  f'  ({total - base["elapsed_s"]:+.3f} s)')
            print(f'{"":22s} {"base":>9s} {"new":>9s} {"delta":>9s}')
            for name in sorted(set(base["groups"]) | set(current["groups"])):
                before = base["groups"].get(name, 0.)
                after = current["groups"].get(name, 0.)
                print(f"{name:22s} {before:9.2f} {after:9.2f} {after-before:+9.2f}")

    if args.json:
        payload = dict(current, compare=summarize(args.compare) if args.compare else None)
        args.json.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf8")
        print(f"\nwrote {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
