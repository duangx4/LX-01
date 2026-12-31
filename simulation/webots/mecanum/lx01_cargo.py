"""One pickup batch of the mobile STEP car with independent, free workpieces."""
import json
import math
import os

from .lx01_mobile import GARAGE, GARAGE_JOINTS, RAW, STAGING, Mobile
from .lx01_gcs_pace import LOADED_REACH_ACCELERATION, validated_loaded_yaw_limits
from .lx01_pick import PIVOT, RAIL, SEATS, ik, swing_radius
from .lx01_station_stops import step_station_stop
from .lx01_task_display import display_confirmation
from .vision import camera_bgr, dark_carrier_caps, detect_blocks

RAW_REVERSE = (0., .9705, math.pi)
# Three nominal cap centres in the reversed chassis frame.
RAW_CAPS = {"near": (0., RAW_REVERSE[1] - 1.17),
            "left": (.08660254, RAW_REVERSE[1] - 1.32),
            "right": (-.08660254, RAW_REVERSE[1] - 1.32)}

class Cargo(Mobile):
    def __init__(self, *args, cargo):
        super().__init__(*args)
        self.cargo = cargo
        first_code = int(self.material.getField("name").getSFString().split()[-1])
        self.pieces = {first_code: self.material}
        for code in range(1, 7):
            piece = self.s.getFromDef(f"CARGO_{code}")
            if piece is not None:
                self.pieces[code] = piece
        self.slots = [None] * 3
        self.slot_index = None
        self.material_code = self.material_id = first_code
        self.colours = {code: code for code in self.pieces}
        self.cap_views = {}
        self.result["turntable"] = "physical free materials on a field-driven indexing disc"

    def step(self):
        super().step()
        if self.ticks % 16:
            return
        states = {}
        for code, piece in self.pieces.items():
            rel = self.body_relative(piece, self.tray)
            errors = [math.dist(rel, [*seat, .033]) for seat in SEATS]
            tilt = math.degrees(math.acos(max(-1., min(1., piece.getOrientation()[8]))))
            states[code] = dict(world_m=piece.getPosition(), in_tray_m=rel, seat_errors_m=errors, tilt_deg=tilt)
            if code in self.slots:
                drift = errors[self.slots.index(code)]
                self.load_drift = max(self.load_drift, drift)
                if drift > .004 or tilt > 4:
                    raise RuntimeError(f"seated code {code} moved {drift:.5f} m, tilt {tilt:.2f} deg")
        row = dict(t=self.s.getTime(), phase=self.phase, active_code=self.material_code, items=states,
                   body_world_m=self.body.getPosition(), indexed_slots=list(self.slots))
        self.cargo.write(json.dumps(row, allow_nan=False) + "\n")

    def note(self, kind, **fields):
        super().note(kind, material_code=self.material_code, material_id=self.material_id, slot=self.slot_index, **fields)

    def transfer_index_angle(self, slot, work_xy, fallback, *, raw=False):
        def axes(x, y):
            joints = ik(x, y, self.travel_z, home=self.home, lift_limits=self.lift_limits)
            return joints["arm_yaw"], joints["arm_reach"]

        work = axes(*work_xy)
        current = self.sensors["tray_yaw"].getValue()
        recovering = self.slots[slot] is None
        best, best_cost = fallback, math.inf
        # Include staying at the present angle and the existing approach.
        for angle in (current, fallback, *map(math.radians, range(-180, 181, 5 if raw else 10))):
            seats = [self.owned_seat(i, angle) for i in range(len(self.slots))]
            try:
                seat = axes(*seats[slot][:2])
            except RuntimeError:
                continue
            occupied = [seats[i] for i, piece in enumerate(self.slots) if piece is not None and i != slot]
            first, last = (work, seat) if recovering else (seat, work)
            path = [(0., -.03), first, last, (0., -.07)]
            if raw:
                # The wrist acquires the piece off the tray. It next needs a
                # clear return stroke, then room to withdraw the empty jaws.
                path = [first, last, (0., -.03)]
                if not self.clear_tray_sweep(first, last, occupied):
                    corner = (first[0], last[1]) if last[1] > first[1] else (last[0], first[1])
                    path.insert(1, corner)
            if not all(self.clear_tray_sweep(a, b, occupied) for a, b in zip(path, path[1:])):
                continue
            # Rank the loaded stroke by its simultaneous yaw/reach motion time,
            # including the cost of turning a tray already carrying material.
            # The ranking keeps the validated limits on purpose: the chosen seat
            # angle also fixes the wrist view, so a faster executed swing must
            # not move the vehicle pose the camera window was designed around.
            reach = max(seat[1], work[1])
            yaw_rate, _ = validated_loaded_yaw_limits(swing_radius(self.home, reach))
            loaded_s = max(1.875*abs(seat[0]-work[0])/yaw_rate,
                           math.sqrt(10/math.sqrt(3)*abs(seat[1]-work[1])/LOADED_REACH_ACCELERATION))
            cost = loaded_s + 1.875*abs(angle-current)*math.sqrt(.048/.6)
            if cost < best_cost:
                best, best_cost = angle, cost
        return best

    def index_on_departure(self, slot, angle, target, previous):
        """Leave the released piece with the tray still, then index outside its sweep."""
        if (not self.revised_step or previous is None or self.slots[previous] is None
                or self.slots[slot] is not None or self.capture is not None
                or self.sensors["arm_lift"].getValue() + self.home[2] < self.travel_z - .001):
            return False
        start = tuple(self.sensors[name].getValue() for name in ("arm_yaw", "arm_reach"))
        end = (target["arm_yaw"], target["arm_reach"])
        # The raised empty jaws can withdraw from directly above their own piece.
        # All other occupied seats remain obstacles until the arm clears the tray.
        others = [self.owned_seat(i) for i, item in enumerate(self.slots)
                  if item is not None and i != previous]
        centre = [(-.111694297, 0., 0.)]
        for step in range(9):
            via = tuple(a + (b - a) * step / 8 for a, b in zip(start, end))
            if not self.clear_tray_sweep(start, via, others):
                break
            # A rotating seat stays inside the 48 mm circle about the tray axis.
            if not self.clear_tray_sweep(via, end, centre, clearance=.065 + .048):
                continue
            if step:
                self.move("leave_seated_piece", arm_yaw=via[0], arm_reach=via[1])
            self.move("index_to_next_pick", tray_yaw=angle, **target)
            return True
        return False

    def select(self, slot, piece_id, *, floor_mark=None, raw_dock=False):
        previous = self.slot_index
        self.slot_index = slot
        self.material_id = piece_id
        self.material_code = self.colours[piece_id]
        self.material = self.pieces[piece_id]
        # Present the selected seat on the side facing the approaching wrist.
        # The other two 60 mm items then stay behind its radial approach.
        sx, sy = SEATS[slot]
        angle = math.remainder(math.pi/4 - math.atan2(sy, sx), math.tau)
        if self.gcs_pace and floor_mark is not None:
            from .lx01_roughing import target_from_odometry
            angle = self.transfer_index_angle(slot, target_from_odometry(self, floor_mark)[:2], angle)
        elif raw_dock:
            # Pre-index for the near seat before exposing the first camera
            # view. The actual camera target still drives the checked transfer.
            angle = self.transfer_index_angle(slot, RAW_CAPS["near"], angle, raw=True)
        if self.gcs_pace and slot > 0 and self.slots[slot] is None:
            if floor_mark is not None:
                xy = target_from_odometry(self, floor_mark)[:2]
                target = ik(*xy, self.travel_z, home=self.home, lift_limits=self.lift_limits)
            elif raw_dock:
                side = self.cap_views.get((self.material_code, True), 0)
                target = dict(arm_yaw=(2.94, -2.94)[side], arm_reach=-.102, arm_lift=0.)
            else:
                target = dict(arm_yaw=0., arm_reach=-.03, arm_lift=0.)
            if self.index_on_departure(slot, angle, target, previous):
                return
        clearance_pose = dict(arm_yaw=0., arm_reach=-.03, arm_lift=0.)
        # From the raised, forward-facing stow the wrist extends away from
        # the tray's swept circle, so the tray may index during that stroke.
        if (self.gcs_pace and abs(self.sensors["arm_yaw"].getValue()) < .005
                and self.sensors["arm_reach"].getValue() >= -.071
                and self.sensors["arm_lift"].getValue() > -.001):
            self.move("index_tray", tray_yaw=angle, **clearance_pose)
        else:
            self.move("clear_tray", **clearance_pose)
            self.move("index_tray", tray_yaw=angle)

    def xyz(self, phase, p):
        if phase.endswith("_over") and abs(p[2] - self.travel_z) < .0001:
            # Pass the exposed seat through the same approach from the front in
            # both directions. Carry the work around the tray at long reach.
            target = ik(*p, home=self.home, lift_limits=self.lift_limits)
            if self.gcs_pace and self.home[2] + self.sensors["arm_lift"].getValue() >= self.travel_z - .001:
                start = (self.sensors["arm_yaw"].getValue(), self.sensors["arm_reach"].getValue())
                end = (target["arm_yaw"], target["arm_reach"])
                occupied = [self.owned_seat(i) for i, piece in enumerate(self.slots)
                            if piece is not None and i != self.slot_index]
                if self.clear_tray_sweep(start, end, occupied):
                    self.move(phase, **target)
                    return
                # Turn at the longer of the two reaches. Check the radial leg
                # and the constant-radius turn individually before moving.
                corner = (start[0], end[1]) if end[1] > start[1] else (end[0], start[1])
                if (self.clear_tray_sweep(start, corner, occupied)
                        and self.clear_tray_sweep(corner, end, occupied)):
                    self.move(phase + "_corner", arm_yaw=corner[0], arm_reach=corner[1])
                    self.move(phase, **target)
                    return
            near_tray = math.dist(p[:2], self.owned_seat(self.slot_index)[:2]) < .004
            if near_tray and abs(self.sensors["arm_yaw"].getValue()) > 1.:
                self.move(phase+"_outside", arm_reach=.045)
                self.move(phase+"_around", arm_yaw=0.)
            if near_tray:
                self.move(phase+"_entry", arm_yaw=0., arm_reach=-.03)
            elif abs(target["arm_yaw"]) > 1.:
                self.move(phase+"_exit", arm_yaw=0., arm_reach=-.03)
                self.move(phase+"_outside", arm_reach=.045)
                self.move(phase+"_around", arm_yaw=target["arm_yaw"])
        super().xyz(phase, p)

    def clear_tray_sweep(self, start, end, occupied, clearance=.065):
        """Check the wrist sweep against other occupied seats at transfer height."""
        if not occupied:
            return True
        yaw, reach = start
        delta = end[0] - yaw
        lo, hi = sorted((reach, end[1]))
        steps = max(1, math.ceil(abs(delta) / math.radians(2)))
        for i in range(steps + 1):
            angle = yaw + delta * i / steps
            c, s = math.cos(angle), math.sin(angle)
            for x, y, _ in occupied:
                dx, dy = x - PIVOT[0], y - PIVOT[1]
                rx = c*dx + s*dy + PIVOT[0] - self.home[0]
                ry = -s*dx + c*dy + PIVOT[1] - self.home[1]
                nearest = max(lo, min(hi, rx*RAIL[0] + ry*RAIL[1]))
                # 60 mm clearance around the TCP plus 5 mm for the arc
                # between samples (max radius 284 mm, half-step 1 degree).
                if math.hypot(rx - nearest*RAIL[0], ry - nearest*RAIL[1]) < clearance:
                    return False
        return True

    def wait_for_cap(self, code, *, side_dock=False, timeout_s=86.4):
        # The positive-yaw exposure can see the near and right seats.
        base = ([("right", 2.94, -.102), ("left", -2.94, -.102)]
                if side_dock else [("front", 0., -.03)])
        # The turntable is static in this fixture, so the view that found a
        # colour once is the view that will find it again. Try it first instead
        # of paying the alternating search on all six pickups. The remembered
        # value stays an index into the canonical list, not into the reordered
        # one, so a later reorder cannot rotate it around.
        order = list(range(len(base)))
        remembered = self.cap_views.get((code, side_dock))
        if remembered in order:
            order.remove(remembered)
            order.insert(0, remembered)
        views = [base[i] for i in order]
        view = 0

        def aim():
            _, yaw, reach = views[view]
            self.move("watch_disc", arm_yaw=yaw, arm_reach=reach, arm_lift=0.)

        aim()
        self.wrist.enable(80)
        try:
            width, height = self.wrist.getWidth(), self.wrist.getHeight()
            focal = width / (2 * math.tan(self.wrist.getFov() / 2))
            depth = self.home[2] + self.sensors["arm_lift"].getValue() + self.wrist_offset[2] - .150
            radius = .015 * focal / depth
            # At the front the wrist starts 80 mm away from the cap. A static
            # first exposure gives no time reserve for the approach and close.
            # Require a measured arrival before starting this longer stroke.
            seen_moving = False
            old = None
            quiet = 0
            deadline = self.s.getTime() + timeout_s
            misses = 0
            while self.s.getTime() < deadline:
                if side_dock and misses >= 4:
                    view = (view + 1) % len(views)
                    aim()
                    seen_moving = False
                    old, quiet, misses = None, 0, 0
                self.hold(.16)
                frame = camera_bgr(self.wrist)
                hits = detect_blocks(frame, code, expected_cap_radius_px=radius)
                if not hits and code == 5:
                    hits = list(dark_carrier_caps(frame, radius, cap_depth_m=depth))
                if len(hits) != 1:
                    misses += 1
                    seen_moving, old, quiet = False, None, 0
                    continue
                u, v = hits[0]["center_px"]
                reach = self.sensors["arm_reach"].getValue()
                x = self.home[0] + reach * RAIL[0] + self.wrist_offset[0] - (v - (height - 1) / 2) * depth / focal
                y = self.home[1] + reach * RAIL[1] + self.wrist_offset[1] - (u - (width - 1) / 2) * depth / focal
                yaw = self.sensors["arm_yaw"].getValue()
                c, s = math.cos(yaw), math.sin(yaw)
                dx, dy = x - PIVOT[0], y - PIVOT[1]
                target = (PIVOT[0] + c*dx - s*dy, PIVOT[1] + s*dx + c*dy, .120)
                location = views[view][0]
                if side_dock:
                    location = min(RAW_CAPS, key=lambda k: math.dist(target[:2], RAW_CAPS[k]))
                    in_window = math.dist(target[:2], RAW_CAPS[location]) < .022
                    if in_window:
                        try:
                            ik(*target[:2], .148, self.home, self.lift_limits)
                        except RuntimeError:
                            in_window = False
                else:
                    in_window = abs(x) <= .04 and .16 < y < .202
                if not in_window:
                    misses += 1
                    # Track the same cap as it approaches the reachable window.
                    seen_moving = old is not None and math.dist(old, target) >= .00045
                    old, quiet = target, 0
                    continue
                if old and math.dist(old, target) < .00045:
                    quiet += 1
                else:
                    quiet = 0
                    if old:
                        seen_moving = True
                old = target
                misses = 0
                if quiet >= 4 and (side_dock or seen_moving):
                    self.cap_views[(code, side_dock)] = order[view]
                    image = f"wrist_{self.material_id}.png"
                    if self.wrist.saveImage(str(self.out / image), 100) != 0:
                        raise RuntimeError("could not save wrist camera exposure")
                    self.note("camera_target", colour=code, view=location, image=image, expected_cap_radius_px=radius,
                              pixel=[u, v], target_body_m=target,
                              still_s=quiet*.16, audit_error_m=math.dist(target[:2], self.body_xyz(self.material)[:2]))
                    return target
            self.wrist.saveImage(str(self.out / f"wrist_timeout_{self.material_id}_{views[view][0]}.png"), 100)
            return None
        finally:
            self.wrist.disable()

    def turn_at_raw(self, reverse):
        self.move("turntable_stow", arm_yaw=0., arm_reach=-.07, arm_lift=0.)
        old, new = (0., math.pi) if reverse else (math.pi, 0.)
        self.go("turntable_retreat", (0., .902, old))
        self.go("turntable_rotate", (0., .902, new))
        self.go("turntable_redock", RAW_REVERSE if reverse else RAW)

    def raw_station(self):
        auto = self.competition_cycle and self.gcs_pace and os.environ.get("LX01_AUTO_PICK") == "1"
        super().raw_station(RAW_REVERSE if auto else RAW)

    def load_batch(self, order):
        auto = self.gcs_pace and os.environ.get("LX01_AUTO_PICK") == "1"
        reversed_dock = auto and abs(math.remainder(self.drive.pose[2] - math.pi, math.tau)) < .02
        for slot, piece_id in enumerate(order):
            self.select(slot, piece_id, raw_dock=reversed_dock)
            if not reversed_dock:
                target = self.wait_for_cap(self.material_code, timeout_s=2. if auto else 86.4)
                if auto and target is None:
                    self.turn_at_raw(True)
                    reversed_dock = True
            if reversed_dock:
                target = self.wait_for_cap(self.material_code, side_dock=True, timeout_s=50.)
                if target is None:
                    self.turn_at_raw(False)
                    reversed_dock = False
                    target = self.wait_for_cap(self.material_code)
            if target is None:
                raise RuntimeError(f"no stationary colour {self.material_code} in reachable wrist window")
            self.pickup(f"raw_{piece_id}", target, merge_lift=self.merge_lift)
            display_confirmation(self, "raw_pick", piece_id)
            seat = self.owned_seat(slot)
            yaw = ik(*seat, home=self.home, lift_limits=self.lift_limits)["arm_yaw"]
            # Offset of the suspended workpiece from the TCP before it touches
            # the seat. All three indexed seats face the same wrist approach.
            c, s = math.cos(yaw), math.sin(yaw)
            offset_x, offset_y = -.00024, .00005
            release = (seat[0] - (offset_x*c - offset_y*s), seat[1] - (offset_x*s + offset_y*c))
            self.store(slot, release)
            self.slots[slot] = piece_id
        self.move("travel_stow", arm_yaw=0., arm_reach=-.07, arm_lift=0.)
        if reversed_dock and self.competition_cycle:
            # Turn clear of the disc before translating with a full tray.
            # Combining the half-turn with the westbound leg lost 20 mm in X.
            self.go("turntable_retreat", (0., .902, math.pi), transit=True)
            self.go("turntable_exit_rotate", (0., .902, 0.), transit=True)
        elif reversed_dock:
            self.turn_at_raw(False)

    def deliver(self, order, rings, bases):
        from ..arena.layout import build_layout
        from ..arena.model import load_config
        marks = build_layout(load_config(verify_rule_hash=False)).staging_placements
        for slot, (piece_id, ring) in enumerate(zip(order, rings)):
            mark = marks[ring - 1]
            pose = (STAGING[0], mark[1], 0.)
            if slot == 0 and self.competition_cycle:
                step_station_stop(self, "staging", pose)
            elif slot:
                self.next_ring("staging", pose)
            else:
                self.go("staging", pose)
            self.select(slot, piece_id, floor_mark=mark)
            self.slots[slot] = None
            self.pickup(f"tray_retrieve_{piece_id}", self.owned_seat(slot),
                        merge_lift=self.merge_lift)
            if ring in bases:
                from .lx01_stack import place_on_lower
                lower = bases[ring]
                if self.colours[lower] != self.material_code:
                    raise RuntimeError("stack colour differs from its base")
                place_on_lower(self, f"stack_{piece_id}", lower, self.pieces[lower], mark)
            else:
                self.offload(mark=mark)
                bases[ring] = piece_id
            display_confirmation(self, "staging_place", piece_id)
            if slot == len(order) - 1 or not self.gcs_pace:
                self.move("staging_stow", arm_yaw=0., arm_reach=-.07, arm_lift=0.)

    def replenish(self, colours):
        from .lx01_pick_scene import free_piece
        # The field crew loads new independent rigid bodies after batch one.
        if any(slot is not None for slot in self.slots):
            raise RuntimeError("field replenishment requires an empty vehicle tray")
        # The three seats rotate with the field fixture, even during replenishment.
        center = self.source.getPosition()
        rotation = self.source.getOrientation()
        platter_yaw = math.atan2(rotation[3], rotation[0])
        vx, vy, vz, _, _, omega = self.source.getVelocity()
        added = []
        for index, colour in enumerate(sorted(colours)):
            piece_id = colour + 6
            if piece_id in self.pieces:
                raise RuntimeError("duplicate replenishment")
            angle = platter_yaw - math.pi / 2 - index * math.tau / 3
            dx, dy = .100 * math.cos(angle), .100 * math.sin(angle)
            name = f"CARGO_{piece_id}"
            src = free_piece(name, colour, center[0] + dx, center[1] + dy)
            self.s.getRoot().getField("children").importMFNodeFromString(-1, src)
            self.pieces[piece_id] = self.s.getFromDef(name)
            self.pieces[piece_id].setVelocity([vx - omega * dy, vy + omega * dx, vz, 0., 0., omega])
            self.colours[piece_id] = colour
            added.append(piece_id)
        self.note("fixture_replenished", new_item_ids=added, platter_yaw_rad=platter_yaw,
                  platter_speed_rad_s=omega)

    def run(self):
        self.raw_dock()
        batches = int(os.environ.get("LX01_BATCHES", "1"))
        orders = self.task["batches"] if self.task else [[1, 2, 3]]
        staging = self.task["staging_slots"] if self.task else [[3, 2, 1]]
        self.result.update(order=orders[0], staging_rings=staging[0])
        bases = {}
        for batch in range(batches):
            order = [colour + 6 * batch for colour in orders[batch]]
            if batch:
                self.replenish(orders[batch])
                self.go("raw_return_nw", (STAGING[0], RAW[1], 0.), transit=True)
                self.raw_station()
            self.load_batch(order)
            if batches == 2:
                from .lx01_roughing import roughing_batch
                roughing_batch(self, batch, order, self.task["roughing_slots"][batch])
            else:
                self.go("west_corner", (STAGING[0], RAW[1], 0.))
            self.deliver(order, staging[batch], bases)
        self.move("return_stow", **GARAGE_JOINTS)
        self.go("return_corner", (-.88, RAW[1], 0.), transit=True)
        self.go("return_clear_turntable", (.30, .96, 0.), transit=True)
        # The fast approach stopped just over the east line. Centre the
        # measured 3.3 mm of fore/aft clearance on this fixed-course return.
        garage = (GARAGE[0] - .0016, *GARAGE[1:]) if self.gcs_pace else GARAGE
        self.go("garage", garage)
        self.result["ok"] = True
