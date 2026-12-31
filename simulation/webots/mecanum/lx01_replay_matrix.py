"""Serial, resumable comparisons of archived LX-01 runs. Never launches Webots."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time


ROOT = Path(__file__).resolve().parents[3]
REPLAY = 'simulation.webots.mecanum.lx01_timed_replay'


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _hash(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _identity(folder, cutoff):
    import cv2
    import numpy

    files = ['run_meta.json', 'mobile_actuators.jsonl', 'mobile_trace.jsonl', 'cargo_trace.jsonl',
             'stack_trace.jsonl', 'result.json', 'worlds/lx01_pick.wbt', 'textures/task.png']
    files += sorted(p.name for pattern in ('qr_*.png', 'task_display_*.png') for p in folder.glob(pattern))
    sources = [Path(__file__)] + [Path(__file__).with_name(f'lx01_{s}.py') for s in
                                ('timed_replay', 'mission_audit', 'release_audit', 'pick')]
    sources += [ROOT / 'raspberry_pi' / f'{s}.py' for s in ('vision', 'task_plan', 'task_display')]
    return dict(cutoff_s=cutoff, python=sys.version, cv2=cv2.__version__, numpy=numpy.__version__,
                referee={str(p.relative_to(ROOT)): _hash(p) for p in sources},
                inputs={name: _hash(folder/name) if (folder/name).is_file() else None for name in files})


def _measure(folder, cutoff, output):
    import psutil

    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', OPENCV_FOR_THREADS_NUM='1',
               OPENCV_OPENCL_RUNTIME='disabled', MKL_NUM_THREADS='1')
    command = [sys.executable, '-m', REPLAY, str(folder), '--cutoff', str(cutoff), '--output', str(output)]
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS if os.name == 'nt' else 0
    start = previous = time.monotonic()
    previous_cpu = 0.
    peak_rss = peak_cpu = 0
    with tempfile.TemporaryFile() as errors, subprocess.Popen(
            command, cwd=ROOT, env=env, creationflags=flags, stdout=subprocess.DEVNULL, stderr=errors) as child:
        try:
            process = psutil.Process(child.pid)
            while child.poll() is None:
                try:
                    # Windows venv python.exe can be a small redirector process.
                    tree = [process, *process.children(recursive=True)]
                    peak_rss = max(peak_rss, sum(p.memory_info().rss for p in tree))
                    cpu = sum(c.user + c.system for c in (p.cpu_times() for p in tree))
                    now = time.monotonic()
                    if now - previous >= .09:
                        pct = 100 * (cpu - previous_cpu) / (now - previous) / (os.cpu_count() or 1)
                        peak_cpu = max(peak_cpu, pct)
                        previous, previous_cpu = now, cpu
                except psutil.NoSuchProcess:
                    pass
                time.sleep(.1)
            code = child.wait()
        finally:
            if child.poll() is None:
                child.terminate()
        errors.seek(0)
        reason = errors.read().decode(errors='replace').strip()[-1500:] if code else None
    resources = dict(scope='replay_process_tree', wall_s=round(time.monotonic() - start, 3), sample_s=.1,
                     peak_rss_bytes=peak_rss, peak_host_cpu_pct=round(peak_cpu, 2), gpu_pct=None)
    return code, reason, resources


def run_one(folder, cutoff, destination):
    folder = Path(folder).resolve()
    destination = Path(destination).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    identity = _identity(folder, cutoff)
    key = _digest(identity)
    output = destination / (key + '.json')
    if output.is_file():
        try:
            cached = json.loads(output.read_text(encoding='utf8'))
            checksum = cached.pop('checksum')
            if (checksum == _digest(cached) and cached['identity'] == identity
                    and cached['replay_status'] == 'verified' and cached['report']):
                return cached, output, True
        except (KeyError, TypeError, ValueError, AttributeError):
            pass  # Incomplete or corrupted checkpoint: recompute only this job.

    with tempfile.TemporaryDirectory(dir=destination) as scratch:
        temp = Path(scratch) / 'report.json'
        code, reason, resources = _measure(folder, cutoff, temp)
        report = None if code else json.loads(temp.read_text(encoding='utf8'))
        meta = json.loads((folder / 'run_meta.json').read_text(encoding='utf8'))
        result = folder / 'result.json'
        try:
            original = json.loads(result.read_text(encoding='utf8')) if result.is_file() else {}
        except ValueError:
            original = {'reason': 'unreadable result.json'}
        # Archive outcome may postdate the cutoff. Keep it separate from timed observations.
        archive = {k: meta.get(k) for k in ('run_id', 'scene_seed', 'task_code_fixture', 'pace_scales',
                                            'gcs_pace', 'race_conditions', 'source_sha256', 'status')}
        archive.update(reason=original.get('reason'), elapsed_s=original.get('elapsed_s'))
        if _identity(folder, cutoff) != identity:
            raise ValueError('input changed during replay; no checkpoint written')
        status = 'failed' if code else ('incomplete' if report['pixels']['missing'] else 'verified')
        record = dict(identity=identity, archive=archive, replay_status=status,
                      error=reason, resources=resources, report=report)
        temp.write_text(json.dumps(dict(record, checksum=_digest(record)), indent=2, allow_nan=False),
                        encoding='utf8')
        temp.replace(output)
    return record, output, False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--cutoff', type=float, default=180.)
    parser.add_argument('--destination', type=Path, default=ROOT / 'logs/lx01-replay')
    args = parser.parse_args()
    failures = 0
    for folder in args.folders:
        try:
            row, path, reused = run_one(folder, args.cutoff, args.destination)
            report = row['report'] or {}
            failures += row['replay_status'] != 'verified'
            print(json.dumps(dict(run=folder.name, reused=reused, archive_status=row['archive']['status'],
                                  replay_status=row['replay_status'], error=row['error'], resources=row['resources'],
                                  summary=report.get('summary'), path=str(path))), flush=True)
        except (OSError, KeyError, ValueError, TypeError) as exc:
            print(f'{folder}: {exc}', file=sys.stderr)
            failures += 1
    return int(bool(failures))


if __name__ == '__main__':
    raise SystemExit(main())
