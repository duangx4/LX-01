"""Deterministic phase timing extracted from controller events.

This reports simulation time only. It deliberately does not assign official
competition points or a time limit; those rules can be supplied later without
changing the recorded event stream.
"""
from __future__ import annotations
import math


def summarize(events, end_time=None):
    if not isinstance(events, list) or not events:
        raise ValueError('timing requires events')
    rows=[];previous=-math.inf
    for event in events:
        if not isinstance(event, dict) or not isinstance(event.get('state'), str):
            raise ValueError('invalid timing event')
        stamp=event.get('time_s')
        if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or stamp<previous:
            raise ValueError('nonmonotonic timing event')
        previous=float(stamp);rows.append((event['state'],previous))
    finish=rows[-1][1] if end_time is None else float(end_time)
    if not math.isfinite(finish) or finish<rows[-1][1]: raise ValueError('invalid timing end')
    durations={}
    for (state,start),(next_state,next_stamp) in zip(rows,rows[1:]):
        durations[state]=durations.get(state,0.)+next_stamp-start
    durations[rows[-1][0]]=durations.get(rows[-1][0],0.)+finish-rows[-1][1]
    return {'event_count':len(rows),'start_time_s':rows[0][1],
            'end_time_s':finish,'total_time_s':finish-rows[0][1],
            'phase_durations_s':durations,
            'fault_time_s':durations.get('fault',0.),
            'recovery_time_s':durations.get('recovery_decision',0.)}
