"""2027 preliminary-round four-group task semantics, independent of Webots.

Rule source: user-supplied 2027 competition PDF, pages 6 and 8.
The second batch's final stack follows colour, not its roughing ring number.
All public ring numbers remain 1-based, as printed on the competition field.
"""
from __future__ import annotations
import re


def competition_task(text):
    if not isinstance(text,str) or re.fullmatch(r'[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}',text) is None:
        raise ValueError('expected colours+positions+colours+positions')
    first,first_positions,second,second_positions=([int(c) for c in part] for part in text.split('+'))
    if len(set(first))!=3 or len(set(second))!=3 or set(first)!=set(second):
        raise ValueError('both batches must contain the same three distinct colours')
    if set(first_positions)!={1,2,3} or set(second_positions)!={1,2,3}:
        raise ValueError('each placement group must be a permutation of rings 1,2,3')
    by_colour=dict(zip(first,first_positions))
    return {'text':text,'batches':[first,second],
            'roughing_slots':[first_positions,second_positions],
            'staging_slots':[first_positions,[by_colour[c] for c in second]],
            'format':'competition-four-group'}
