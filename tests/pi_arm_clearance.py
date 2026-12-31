"""Rev2 mesh bounds against upright material in non-target tray seats, offline."""
import math

import numpy as np

from simulation.webots.arena.material import _PROFILE, base_radius
from simulation.webots.mecanum.lx01_clearance import JOINTS, distances, meshes, transform_parts
from simulation.webots.mecanum.lx01_pick import OPEN, PIVOT, RAIL, SEATS
from tests.pi_arm_timing import HOME, floor_axes, seat_xy
from tests.pi_empty_arm import ROUGH
from tests.pi_wrist_bench import _MANIFEST, _STEP


CENTRE_Z = .079113254+.033
HEIGHT = _PROFILE[-1][0]
JAW_Z = .292718395
PARTS = ('jaw_left', 'jaw_right', 'arm_reach', 'arm_lift')
APERTURE = OPEN+.002


def _boxes(faces, name, transforms):
    """Per-face bounds in the pre-yaw, zero-reach frame, over the whole jaw arc."""
    low, high = faces.min(axis=1), faces.max(axis=1)
    if name.startswith('jaw_'):
        rotations, shifts = transforms[name]
        other = faces @ rotations[1].T + shifts[1]
        pivot = (-.021412, .141578, JAW_Z) if name == 'jaw_left' else (.003524, .139783, JAW_Z)
        # The sagitta bounds the error of every arc relative to its chord.
        radius = np.linalg.norm(faces-pivot, axis=2).max(axis=1, keepdims=True)
        pad = radius*(1-math.cos(APERTURE/2))
        low = np.minimum(low, other.min(axis=1))-pad
        high = np.maximum(high, other.max(axis=1))+pad
    return (low+high)/2, (high-low)/2


class NeighbourEnvelope:
    def __init__(self):
        parts = meshes(_MANIFEST.parent)
        samples = np.zeros((2, 18+len(JOINTS)))
        samples[:, 4:13] = np.eye(3).ravel()
        samples[1, 18+JOINTS.index('arm_grip')] = APERTURE
        samples[1, 18+JOINTS.index('right_follower')] = -APERTURE
        transforms = transform_parts(samples, JAW_Z)
        self.boxes = {}
        for name in (*PARTS, 'arm_yaw'):
            tri = parts[name]
            spec = _STEP['parts'][name]
            if (len(tri) != spec['facets'] or not np.isfinite(tri).all() or
                    not np.allclose([tri.min(axis=(0, 1)), tri.max(axis=(0, 1))],
                                    np.asarray(spec['bbox_mm'])/1000, rtol=0, atol=1e-6)):
                raise ValueError('unexpected Rev2 surface')
            if name != 'arm_yaw':
                self.boxes[name] = _boxes(tri, name, transforms)
        self.mast = float(np.linalg.norm(parts['arm_yaw'][:, :, :2]-PIVOT, axis=2).max())

    def overhead(self):
        # Include a 1 mm height tolerance and the complete 0..10 degree index.
        moving = {name: float((mid[:, 2]-extent[:, 2]).min())+.189-HOME[2]-CENTRE_Z-HEIGHT/2
                  for name, (mid, extent) in self.boxes.items()}
        moving['arm_yaw'] = min(math.dist(PIVOT, seat_xy(i, angle))-self.mast-base_radius()
                                -2*math.hypot(*SEATS[i])*math.sin(math.radians(2.5))
                                for i in range(3) for angle in (0., math.radians(10)))
        return {name: d*1000 for name, d in moving.items()}

    def stroke(self, axes, bottom, xy):
        """Screen an entire vertical stroke, including possible jaw motion at any Z."""
        a, reach = axes
        if not (all(map(math.isfinite, (*axes, *xy, bottom))) and abs(a) <= math.pi
                and -.12 <= reach <= .055 and HOME[2]+_STEP['lift_limits_m'][0] <= bottom < .189):
            raise ValueError('invalid vertical envelope')
        # The material cylinder remains upright under the inverse yaw rotation.
        x, y = xy[0]-PIVOT[0], xy[1]-PIVOT[1]
        c, s = math.cos(a), math.sin(a)
        centre = np.array((PIVOT[0]+c*x+s*y, PIVOT[1]-s*x+c*y, CENTRE_Z+(HOME[2]-bottom)/2))
        height = HEIGHT+HOME[2]-bottom
        result = {'arm_yaw': (math.hypot(x, y)-self.mast-base_radius())*1000}
        for name, (mid, extent) in self.boxes.items():
            offset = centre.copy()
            if name != 'arm_lift':
                offset[:2] -= np.asarray(RAIL)*reach
            gap = distances(mid-offset, base_radius(), height/2, extent)
            result[name] = float(gap.min())*1000
        return result


def audit_envelope(rows):
    """Only non-target tray cargo is screened. Nonpositive = unresolved, not a hit."""
    envelope = NeighbourEnvelope()
    overhead = envelope.overhead()
    worst = {}
    counts = dict(routes=0, strokes=0, neighbour_checks=0, unresolved=0)
    for key, row in rows.items():
        routes = row['experiment']['routes']
        if not row['valid'] or tuple(r['index'] for r in routes) != ROUGH:
            raise ValueError('incomplete vertical matrix')
        for route in routes:
            i = route['index']
            seat = i % 3
            placing = i % 12 < 6
            angle = math.radians(10) if seat == 0 else 0.
            neighbours = range(seat+1, 3) if placing else range(seat)
            occupied = [list(seat_xy(j, angle)) for j in neighbours]
            if route['tray'] != angle or route['occupied'] != occupied or route['empty']['index'] != i:
                raise ValueError('unexpected tray occupancy')
            counts['routes'] += 1
            for leg, axes in (('entry', route['entry']['path'][-1]), ('exit', route['exit']['path'][0])):
                point = seat_xy(seat, angle) if (leg == 'entry') == placing else route['point']
                if math.dist(axes, floor_axes(point)) > 1e-9:
                    raise ValueError('unexpected vertical endpoint')
                counts['strokes'] += 1
                for j, xy in zip(neighbours, occupied):
                    gaps = envelope.stroke(axes, route['empty'][leg+'_z'], xy)
                    counts['neighbour_checks'] += 1
                    counts['unresolved'] += min(gaps.values()) <= 0
                    for name, gap in gaps.items():
                        if name not in worst or gap < worst[name]['bound_mm']:
                            worst[name] = dict(bound_mm=gap, key=key, index=i, leg=leg, neighbour=j)
    if not counts['neighbour_checks']:
        raise ValueError('empty vertical matrix')
    return dict(step=_STEP['source_sha256'], high_mm=overhead, vertical=worst, counts=counts,
                clear=min(overhead.values()) > 0 and counts['unresolved'] == 0)
