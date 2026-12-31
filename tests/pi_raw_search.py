"""Single-wrist search experiments. Phase is private to the renderer and judge."""
from collections import Counter
from dataclasses import asdict
import math
from pathlib import Path
import tempfile

import cv2

from raspberry_pi.mission_runtime import MissionNavigationError
from raspberry_pi.vision import detect_blocks
from tests.pi_arm_timing import ViewBench, ViewNavigator, audit, command_ms
from tests.pi_cruise_bench import SharedWindow
from tests.pi_cruise_report import runs
from tests.pi_dwell import turntable
from tests.pi_empty_arm import archived_access, charge_access
from tests.pi_wrist_bench import WristDisc, wrist_pose
from tests.pi_wrist_phases import mission
from tests.test_pi_logged_e2e import FIRST, SECOND


SINGLE = 'logs/pi-joint-views-t9o42822'
PAIRED = 'logs/pi-joint-views-vzile_vx'
RAW = (0, 1, 2, 12, 13, 14)
STAGES = ('settle', 'switch', 'seek', 'quiet', 'no_motion', 'expired', 'aim', 'recheck')
HOLD = (40, 40)
# The pickup loop also counts a visible cap outside the pickup windows as a miss.
# Leave one 10 s revolution plus margin before its fallback changes the wrist.
ORBIT = (72, 72)
READY = (0., -.030)
SCOUT = (-1.48, .055)
TURN_SCOUT = (3.12, -.020)
SIDE_REACH = -.070
VARIABLE = (11500, 13000, 11900, 12500)
SHORT = (8800, 10600, 8500, 9600)


def probe_cases():
    offsets = (3.7, 9.4, 14.6, 18.3)
    return [(code, offsets[(i+2*j+k) % len(offsets)], .993, period, direction, 'centre')
            for i, code in enumerate((FIRST, SECOND)) for j, period in enumerate((6., 8., 10.))
            for k, direction in enumerate((-1, 1))]


def breakdown(row):
    """Partition logged time; rotation is a separate, overlapping environment clock."""
    exp = row['experiment']
    search = exp['search']
    motion = turntable(row['offset'], exp['period_s'], exp['direction'], row.get('dwells_ms'))
    if (len(row['waits']) != 6 or len(search['samples']) != row['frames'] or
            len(search['changes']) != 6+len(row['switches']) or len(exp['authorizations']) != 6):
        raise ValueError('incomplete raw timeline')
    aims = {t: (seen, allowed) for t, seen, allowed in search['aims']}
    if len(aims) != len(search['aims']) or sum(ok for _, ok in aims.values()) != 6:
        raise ValueError('invalid aim history')
    result = []
    counted = 0
    for pick, index in enumerate(RAW):
        start = row['docks'][index][2]
        close = start+row['waits'][pick]
        samples = [s for s in search['samples'] if start < s['ms'] <= close]
        changes = [c for c in search['changes'] if c['pick'] == pick]
        switches = [s for s in row['switches'] if s[1] == pick]
        commands = [(op, t) for op, t in row['commands'] if start <= t <= close]
        counted += len(samples)
        if (len(samples) < 6 or [op for op, _ in commands] != ['aim', 'close'] or commands[-1][1] != close
                or len(changes) != len(switches)+1 or changes[0]['start'] != start
                or samples[-1]['ms'] != close or samples[-1]['epoch'] == samples[-2]['epoch']):
            raise ValueError('unexpected raw action sequence')
        aim = commands[0][1]
        seen, allowed = aims.get(aim, (None, False))
        quiet = samples[-6:-1]
        if (not allowed or exp['authorizations'][pick] != [seen, close]
                or [s['ms'] for s in quiet] != list(range(aim-640, aim+1, 160))
                or len({s['epoch'] for s in quiet}) != 1 or any(not s['point'] for s in samples[-6:])
                or any(math.dist(a['point'], b['point']) >= .00045 for a, b in zip(quiet, samples[-5:]))
                or any(math.dist(a['point'], b['point']) > .0008 for a in quiet for b in quiet)):
            raise ValueError('unconfirmed raw exposure')
        stages = Counter(dict.fromkeys(STAGES, 0))
        stages.update(settle=changes[0]['end']-start, aim=close-aim-80, recheck=80, quiet=640)
        turns = {s[0]: c['end'] for s, c in zip(switches, changes[1:])}
        cursor = changes[0]['end']
        denials = []
        for sample in samples[:-1]:
            t = sample['ms']
            if cursor in turns:
                stages['switch'] += turns[cursor]-cursor
                cursor = turns[cursor]
            if t-cursor != (80 if sample is samples[0] else 160):
                raise ValueError('unaccounted capture delay')
            if t <= aim-640:
                if t in aims:
                    witness, ok = aims[t]
                    if ok:
                        raise ValueError('unexpected re-aim')
                    denials.append((t, witness))
                    stages['no_motion' if witness is None else 'expired'] += t-cursor
                else:
                    stages['seek'] += t-cursor
            cursor = t
        if sum(stages.values()) != close-start or min(stages.values()) < 0:
            raise ValueError('raw clock mismatch')
        rotation_ms = round((motion.angle(close/1000)-motion.angle(start/1000))
                            * motion.direction * motion.period*1000/math.tau)
        result.append(dict(start=start, aim=aim, close=close, seen=seen, stages=stages,
                           rotation_ms=rotation_ms, switches=len(switches), denials=denials))
    if counted != row['frames'] or len(aims) != 6+sum(len(r['denials']) for r in result):
        raise ValueError('orphan exposure or aim')
    return result


class SearchWindow(SharedWindow):
    def __init__(self, disc, lower_ms, *, track, guide, lead=False):
        super().__init__(disc, lower_ms)
        if lead and not guide:
            raise ValueError('early side transition requires window guidance')
        self.track_when_visible = track
        self.guide = guide
        self.lead = lead
        self.view = None
        self.windows = disc.windows
        self.visited = set()
        self.turn = None
        self.samples = []
        self.aims = []

    def remaining_side(self):
        if len(self.visited) == 2:
            remaining, = set(self.windows)-self.visited
            if abs(remaining[0]) > .022:
                return remaining[0]
        return 0.

    def scout(self, ms, view, image, centre):
        """Stationary scan pose: share only the time of verified motion."""
        points = {}
        for colour in self.frames:
            hits = [] if image is None else detect_blocks(image, colour, expected_cap_radius_px=self.radius_px)
            point = None
            if len(hits) == 1:
                xy = self.project(*hits[0]['center_px'])
                # Translate the measured orbit to the tracker's nominal centre.
                point = tuple(a-b+c for a, b, c in zip(xy, centre, self.centre))
                points[colour] = point
            self._track(ms, view, colour, point)
        return dict(ms=ms, points=points, motion_ms=self.motion_ms)

    def observe(self, ms, view, colour, point):
        others = super().observe(ms, view, colour, point)
        self.view = view
        self.samples.append(dict(ms=ms, epoch=view.epoch, colour=colour,
                                 point=point, others=others, motion_ms=self.motion_ms))
        self.turn = None
        if not self.guide or point is not None:
            return
        # Two observed pickups leave only one nominal stop. It can guide the
        # camera, never authorize a pickup. Each view covers the near stop.
        if self.remaining_side()*view.yaw > 0:
            self.turn = (view, 'remaining')
            return
        # A stationary neighbour with no target suggests the other side.
        recent = self.samples[-3:]
        if len(recent) == 3 and all(s['epoch'] == view.epoch and s['point'] is None
                                   and s['ms'] == ms-320+160*i for i, s in enumerate(recent)):
            for other, xy in others.items():
                if (any(math.dist(xy, w) < .022 for w in self.windows) and
                        all(other in s['others'] and math.dist(xy, s['others'][other]) < .00045
                            for s in recent)):
                    self.turn = (view, 'stationary_neighbour')
                    return

    def can_close(self, ms):
        if not super().can_close(ms):
            return False
        point = self.samples[-1]['point']
        self.visited.add(min(self.windows, key=lambda w: math.dist(point, w)))
        if len(self.authorizations) % 3 == 0:
            self.visited.clear()
        return True

    def can_aim(self, ms):
        allowed = super().can_aim(ms)
        self.aims.append((ms, self.motion_ms, allowed))
        # The near window is visible from both sides. If the second material
        # is quiet there but cannot be picked, change sides while waiting for
        # the next rotation. A new epoch discards the entire quiet interval.
        if (not allowed and self.lead and self.minimum_dwell_ms is not None
                and len(self.visited) == 1 and self.view is not None):
            first, = self.visited
            point = self.samples[-1]['point']
            if (first[0]*self.view.yaw < -.022 and point is not None and
                    any(abs(w[0]) < .022 and math.dist(point, w) < .022 for w in self.windows)):
                self.turn = (self.view, 'near_wait')
        return allowed


class SearchDisc(WristDisc):
    def __init__(self, port, motion, lower_ms, *, track, guide, focus=False, profiled=False, lead=False):
        super().__init__(port, motion)
        self.changes = []
        self.reasons = []
        self.focus, self.profiled = focus, profiled
        self.pickup_window = SearchWindow(self, lower_ms, track=track, guide=guide, lead=lead)
        self.capture = self.pickup_window.capture

    def capture(self, interval_ms):
        window = self.pickup_window
        if interval_ms == 160 and window.turn and window.turn[0] == self.port.view:
            previous = self.port.view
            if self.next_view() is not True or not self.port.view or previous == self.port.view:
                raise RuntimeError('raw_view_unconfirmed')
        return super().capture(interval_ms)

    def next_view(self):
        turn = self.pickup_window.turn
        self.reasons.append(turn[1] if turn and turn[0] == self.port.view else 'miss_limit')
        self.pickup_window.turn = None
        if not self.profiled:
            return super().next_view()
        yaw = self.port.view.yaw
        self.index = 1-self.index
        goal = (2.94, -2.94)[self.index]
        self.switches.append((self.port.ms, self.pick, abs(goal-yaw)))
        self.port.sleep(command_ms((yaw, self.watch_reach), (goal, self.watch_reach),
                                   self.port.pace, loaded=False)/1000)
        return self.watch()

    def watch(self):
        start = self.port.ms
        yaw = (2.94, -2.94)[self.index]
        reach = self.watch_reach
        if self.focus and self.pickup_window.remaining_side()*yaw < 0:
            reach = SIDE_REACH
        # Keep the original settling budget and charge a separate radial stroke.
        previous = self.changes[-1]['reach'] if self.changes else self.watch_reach
        if previous != reach:
            self.port.sleep(command_ms((yaw, previous), (yaw, reach), self.port.pace, loaded=False)/1000)
        ok = super().watch(reach)
        self.changes.append(dict(start=start, end=self.port.ms, pick=self.pick,
                                 index=self.index, reach=reach, pose=asdict(self.port.view)))
        return ok


class SearchNavigator(ViewNavigator):
    def _approach(self, target):
        super()._approach(target)
        if target == self.RAW_TURN and self.after_turn and not self.after_turn():
            raise MissionNavigationError('raw_scout_unconfirmed')


class SearchBench(ViewBench):
    navigation_model = SearchNavigator

    def __init__(self, pace, actions, *, paired=False, lower_ms=11500, centred=False,
                 track=False, guide=False, scout=False, bridge=False, focus=False, profiled=False,
                 after_turn=False, lead=False, empty_strokes=None):
        super().__init__(pace, actions, paired=paired)
        if (bridge or after_turn) and not scout:
            raise ValueError('scan options require parked scout')
        self.disc = SearchDisc(self, self.disc.motion, lower_ms, track=track, guide=guide,
                               focus=focus, profiled=profiled, lead=lead)
        self.scout = scout
        self.after_turn = after_turn
        self.bridge = bridge
        self.empty_strokes = empty_strokes
        self.scans_raw = []
        self.label += '-search'
        if empty_strokes is not None:
            self.label += '-vertical'
        if scout:
            self.label += '-scout'
        if after_turn:
            self.label += '-turn'
        if bridge:
            self.label += '-bridge'
        if focus:
            self.label += '-focus'
        if profiled:
            self.label += '-profiled'
        if track:
            self.label += '-track'
        if guide:
            self.label += '-guide'
        if lead:
            self.label += '-lead'
        if centred:
            self.disc.watch_reach = -.110
            self.label += '-centred'

    def plan_transfer(self, action, point):
        plan = super().plan_transfer(action, point)
        if self.empty_strokes is not None:
            charge_access(plan, self.empty_strokes)
        return plan

    def navigator_type(self, *args, **kwargs):
        nav = super().navigator_type(*args, **kwargs)
        nav.after_turn = self.parked_scan if self.after_turn else None
        return nav

    def observe_station(self, station, target):
        ok = super().observe_station(station, target)
        if not ok or station != 'raw' or not self.scout or self.after_turn:
            return ok
        return self.parked_scan()

    def parked_scan(self):
        if not self.stow() or any(self.inventory.tray) or self.inventory.arm.held is not None:
            return False
        parked = self.parked()
        if not parked or parked[0] != 'raw':
            return False
        # Use only the parked estimate, not the rendered chassis pose.
        x, y, a = self.tracker.pose
        dx, dy = self.layout.raw_material_center
        dx, dy = dx-x, dy-y
        centre = (math.cos(a)*dx+math.sin(a)*dy, math.cos(a)*dy-math.sin(a)*dx)
        start = self.ms
        goal = TURN_SCOUT if self.after_turn else SCOUT
        leg = command_ms(READY, goal, self.pace, loaded=False)
        self.sleep((leg+160)/1000)
        self.epoch += 1
        self.view = wrist_pose(self.epoch, dict(arm_yaw=goal[0], arm_reach=goal[1], arm_lift=0.))
        window = self.disc.pickup_window
        frames = []
        for i in range(7 if self.bridge else 5):
            self.sleep(.160 if i else .080)
            if self.parked() != parked or self.tracker.pose != (x, y, a):
                return False
            frames.append(window.scout(self.ms, self.view, self.disc.render(self.view), centre))
            if window.motion_ms is not None and window.motion_ms > start:
                break
            # A cap crossed the image edge. Do not combine partial tracks;
            # pay for up to two further exposures in the same pose instead.
            if i == 4 and all(f['points'].keys() == frames[0]['points'].keys() for f in frames):
                break
        self.sleep((leg+160)/1000)
        self.scans_raw.append(dict(start=start, end=self.ms, leg_ms=leg, view=asdict(self.view),
                                   centre=centre, tracker=self.tracker.pose, frames=frames))
        self.view = None
        return self.parked() == parked and self.tracker.pose == (x, y, a)

    def metrics(self):
        result = super().metrics()
        window = self.disc.pickup_window
        if self.scout:
            result['checks'] &= len(self.scans_raw) == 2
            budget = result['budget_ms']
            if budget:
                for i, scan in enumerate(self.scans_raw):
                    duration = scan['end']-scan['start']
                    budget['navigation'] -= duration
                    budget['observation'] += duration
                    if i:
                        budget['transfers'] -= duration
        result['search'] = dict(samples=window.samples, aims=window.aims, changes=self.disc.changes,
                                scout=self.scout, bridge=self.bridge, scans=self.scans_raw,
                                after_turn=self.after_turn,
                                track=window.track_when_visible, guide=window.guide, lead=window.lead,
                                reasons=self.disc.reasons,
                                watch_reach=self.disc.watch_reach, focus=self.disc.focus,
                                profiled=self.disc.profiled)
        return result


def scenarios(folder, *, threshold=(8, 8), lower_ms=11500, dwells_ms=None):
    result = {}
    for key, rpm, row in runs(folder, threshold=threshold, lower_ms=lower_ms, dwells_ms=dwells_ms):
        if key in result or rpm != 120 or key[-1] != 'centre' or not row['valid']:
            raise ValueError(f'unexpected search case: {key}')
        result[key] = row
    if not result:
        raise ValueError('empty search matrix')
    return result


def replay(keys, *, threshold=(8, 8), dwells_ms=None, empty=False, **options):
    cv2.setNumThreads(1)
    if cv2.getNumThreads() != 1:
        raise RuntimeError('expected one OpenCV worker')
    pace, actions, _ = audit()
    strokes = archived_access(actions) if empty else None
    out = Path(tempfile.mkdtemp(prefix='pi-search-', dir='logs'))
    print(out, threshold, dwells_ms, 'vertical:', empty, options, flush=True)
    for code, offset, traction, period, direction, route in sorted(keys):
        if route != 'centre':
            raise ValueError('not a centre route')
        mission(out, code, offset, threshold, traction=traction, period=period, direction=direction,
                bench=SearchBench(pace, actions, empty_strokes=strokes, **options), dwells_ms=dwells_ms)
    return out
