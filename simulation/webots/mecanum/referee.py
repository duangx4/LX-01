"""Independent simulation referee for a completed handling episode.

The referee checks observable run invariants and can optionally apply a time
limit supplied by the caller. It does not invent official point values or
penalties while the competition rule is not encoded in the project.
"""
from __future__ import annotations
import math


def evaluate(result: dict, *, time_limit_s: float | None = None) -> dict:
    if not isinstance(result, dict): raise ValueError('invalid referee result')
    if time_limit_s is not None and (not isinstance(time_limit_s,(int,float)) or
                                     not math.isfinite(time_limit_s) or time_limit_s<=0):
        raise ValueError('invalid time limit')
    bridge=result.get('bridge',{});timing=result.get('timing',{})
    checks={
        'episode_complete': result.get('ok') is True and result.get('failure') is None,
        'bridge_clean': all(bridge.get(key,0)==0 for key in ('dropped','stale','duplicate','crc_errors')),
        'timing_finite': isinstance(timing.get('total_time_s'),(int,float)) and math.isfinite(timing['total_time_s']),
        'no_fault_time': timing.get('fault_time_s',0)==0,
    }
    checks['within_time_limit']=(checks['timing_finite'] and timing['total_time_s']<=time_limit_s) if time_limit_s is not None else None
    # None means the caller intentionally did not supply an official limit;
    # it is reported but does not fail the invariant-only referee.
    passed=all(value is not False for value in checks.values())
    return {'schema':'car_simulation_referee/v1','passed':passed,
            'checks':checks,'time_limit_s':time_limit_s,
            'scoring':'invariants_only; official points and penalties not configured'}
