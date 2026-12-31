"""Bounded SE(2) lattice A* for the known static arena; standard library only.

Translation and rotation can be commanded together. Every edge sweeps the whole
rectangular body. No sensor observations or hardware commands are used.
"""
from __future__ import annotations

import heapq
import math
import time


def angle_delta(a, b):
    return math.atan2(math.sin(b-a), math.cos(b-a))


class Planner:
    def __init__(self, layout, params, *, resolution=.05, headings=16, clearance=.01, linear_limit=.12, yaw_limit=.5):
        if (not math.isfinite(resolution) or not .02 <= resolution <= .1 or
                isinstance(headings, bool) or not isinstance(headings, int) or not 4 <= headings <= 32 or
                not math.isfinite(clearance) or not .005 <= clearance <= .05):
            raise ValueError('Invalid planner configuration')
        self.layout, self.p = layout, dict(params)
        if not all(math.isfinite(v) and v > 0 for v in (linear_limit,yaw_limit)):
            raise ValueError("Invalid planner speed limits")
        self.linear_limit=min(linear_limit,params["max_linear_m_s"])
        self.yaw_limit=min(yaw_limit,params["max_yaw_rad_s"])
        self.resolution, self.headings, self.clearance = resolution, headings, clearance
        self.radius = math.hypot(params['length_m'], params['width_m'])/2
        self.sample_distance = .01
        self._allowed = {}

    def allowed(self, pose):
        key = tuple(pose)
        if key not in self._allowed:
            # Any point between adjacent samples is <=5mm from a sample's
            # body. The extra 5mm square inflation contains that Euclidean ball.
            margin = self.clearance+self.sample_distance/2
            self._allowed[key] = self.layout.check_robot_pose(
                *pose, length=self.p['length_m']+2*margin,
                width=self.p['width_m']+2*margin)['allowed']
        return self._allowed[key]

    def edge_allowed(self, start, end):
        dx, dy = end[0]-start[0], end[1]-start[1]
        da = angle_delta(start[2], end[2])
        travel = math.hypot(dx, dy)+self.radius*abs(da)
        count = max(1, math.ceil(travel/self.sample_distance))
        for i in range(count+1):
            t = i/count
            if not self.allowed((start[0]+t*dx, start[1]+t*dy, start[2]+t*da)):
                return False
        return True

    def transition_time(self, start, end):
        """Estimate concurrent motion time under chassis and wheel limits."""
        dx, dy = end[0]-start[0], end[1]-start[1]
        da = angle_delta(start[2], end[2])
        distance = math.hypot(dx, dy)
        linear_limit = self.linear_limit
        yaw_limit = self.yaw_limit
        duration = max(distance/linear_limit, abs(da)/yaw_limit)
        r = self.p['wheel_radius_m']
        k = (self.p['wheelbase_m']+self.p['track_m'])/2
        max_wheel = self.p['max_wheel_rad_s']
        # Account for changing wheel demand as the body rotates along the edge.
        for index in range(9):
            yaw = start[2]+da*index/8
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = c*dx+s*dy, -s*dx+c*dy
            rates = ((vx-vy-k*da)/r, (vx+vy+k*da)/r,
                     (vx+vy-k*da)/r, (vx-vy+k*da)/r)
            duration = max(duration, max(map(abs, rates))/max_wheel)
        return duration

    def estimate(self, pose, goal):
        """Remaining-time bound, derived from the limits this planner was built with.

        A fixed 0.12 m/s here is only right for the slow handling profile. At race
        pace it overstates the remaining time eightfold, which makes the search
        greedy: it still returns a legal path, but on a cluttered field that path
        is up to 24% more expensive (measured on four-pole draws).
        """
        return max(math.hypot(goal[0]-pose[0], goal[1]-pose[1])/self.linear_limit,
                   abs(angle_delta(pose[2], goal[2]))/self.yaw_limit)

    def plan(self, start, goal, *, max_expansions=20000, timeout_s=15.):
        if (len(start) != 3 or len(goal) != 3 or
                not all(math.isfinite(v) for v in (*start, *goal)) or
                isinstance(max_expansions, bool) or not isinstance(max_expansions, int) or max_expansions < 1 or
                not math.isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError('Invalid planning request')
        start, goal = tuple(start), tuple(goal)
        self._allowed = {}  # Never reuse collision decisions across map changes.
        began = time.monotonic()
        expanded = 0

        def result(status, path=()):
            return {'schema': 'car_path_plan/v1', 'status': status, 'path': list(path),
                    'start': start, 'goal': goal, 'expanded': expanded,
                    'wall_time_s': time.monotonic()-began,
                    'resolution_m': self.resolution, 'heading_bins': self.headings,
                    'clearance_m': self.clearance}

        if not self.allowed(start): return result('invalid_start')
        if not self.allowed(goal): return result('invalid_goal')
        origin = (0, 0, 0)

        def pose(node):
            return (start[0]+node[0]*self.resolution, start[1]+node[1]*self.resolution,
                    start[2]+node[2]*2*math.pi/self.headings)

        pending = [(self.estimate(start, goal), 0., origin)]
        costs, parent = {origin: 0.}, {}
        translations = ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))
        moves = [(dx,dy,da) for dx,dy in translations for da in (-1,0,1)]
        moves += [(0,0,1),(0,0,-1)]
        while pending:
            if expanded >= max_expansions: return result('budget_exhausted')
            if time.monotonic()-began >= timeout_s: return result('timeout')
            _, cost, node = heapq.heappop(pending)
            if cost != costs[node]: continue
            current = pose(node)
            expanded += 1
            if math.hypot(current[0]-goal[0], current[1]-goal[1]) <= max(.3,self.resolution*1.5):
                approach = (goal[0], goal[1], current[2])
                # A direct off-grid endpoint connection can cut a narrow
                # corner. Also try axis-aligned connectors, all swept and
                # included in the returned executable path.
                connectors = [[current,goal], [current,approach,goal],
                    [current,(current[0],goal[1],current[2]),approach,goal],
                    [current,(goal[0],current[1],current[2]),approach,goal]]
                for connector in connectors:
                    if all(self.edge_allowed(a,b) for a,b in zip(connector,connector[1:])):
                        nodes = [node]
                        while nodes[-1] in parent: nodes.append(parent[nodes[-1]])
                        path = [pose(n) for n in reversed(nodes)] + connector[1:]
                        path = self.simplify(path, deadline=began+timeout_s)
                        if path is None or time.monotonic()-began >= timeout_s:
                            return result('timeout')
                        return result('ok', path)
            for dx, dy, da in moves:
                neighbor = (node[0]+dx, node[1]+dy, (node[2]+da) % self.headings)
                target = pose(neighbor)
                candidate = cost+self.transition_time(current,target)
                if candidate >= costs.get(neighbor, math.inf): continue
                if not self.allowed(target) or not self.edge_allowed(current, target): continue
                costs[neighbor], parent[neighbor] = candidate, node
                heapq.heappush(pending, (candidate+self.estimate(target, goal), candidate, neighbor))
        return result('no_path')

    def simplify(self, path, *, deadline=None):
        """Shortcut swept paths, including translations with concurrent turns."""
        output = [path[0]]
        index = 0
        while index < len(path)-1:
            selected = index+1
            for j in range(len(path)-1, index, -1):
                if deadline is not None and time.monotonic() >= deadline: return None
                a, b = path[index], path[j]
                if self.edge_allowed(a, b):
                    selected = j
                    break
            if any(abs(a-b)>1e-12 for a,b in zip(output[-1], path[selected])):
                output.append(path[selected])
            index = selected
        return output


class TransferPlanner(Planner):
    """Try direct and one-corner transfers on the static arena before lattice search."""

    def allowed(self, pose):
        # Nearby feedback updates sweep almost the same corridor. Reuse only
        # cells whose entire XY/yaw range fits, including the furthest corner.
        x, y, yaw = pose
        cell = (round(x/.004), round(y/.004), round(yaw/.01))
        if cell not in self._allowed:
            margin = self.clearance + self.sample_distance/2
            radius = math.hypot(self.p['length_m']/2+margin, self.p['width_m']/2+margin)
            extra = math.hypot(.002, .002) + radius*.005
            pad = 2*(margin + extra)
            self._allowed[cell] = self.layout.check_robot_pose(
                cell[0]*.004, cell[1]*.004, cell[2]*.01,
                length=self.p['length_m']+pad, width=self.p['width_m']+pad)['allowed']
        if self._allowed[cell]:
            return True
        # A blocked cell can contain a legal pose. Do not cache it as free.
        pad = 2*self.clearance + self.sample_distance
        return self.layout.check_robot_pose(*pose, length=self.p['length_m']+pad,
                                            width=self.p['width_m']+pad)['allowed']

    def _leg_cost(self, a, b):
        # Local wheel saturation varies through a turn. transition_time's
        # worst orientation is useful for a timeout, but biases route ranking.
        da = angle_delta(a[2], b[2])
        steps = max(1, math.ceil(abs(da) / .1))
        cost = 1.5  # session startup, proportional approach and stopped frames
        previous = a
        for i in range(1, steps+1):
            f = i/steps
            point = (a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f, a[2]+da*f)
            cost += self.transition_time(previous, point)
            previous = point
        return cost

    def _transfers(self, start, goal):
        yield [start, goal]
        yield [start, (*goal[:2], start[2]), goal]
        axis = round(start[2]/(math.pi/2)) * (math.pi/2)
        for corner in ((start[0], goal[1]), (goal[0], start[1])):
            incoming, outgoing = (*corner, start[2]), (*corner, goal[2])
            yield [start, incoming, goal]
            yield [start, outgoing, goal]
            yield [start, incoming, outgoing, goal]
            yield [start, (*corner, axis), outgoing, goal]

    def plan(self, start, goal):
        self._allowed.clear()
        if not self.allowed(start) or not self.allowed(goal):
            return super().plan(start, goal)

        def cost(path):
            return sum(self._leg_cost(a, b) for a, b in zip(path, path[1:]))

        for path in sorted(self._transfers(start, goal), key=cost):
            if all(self.edge_allowed(a, b) for a, b in zip(path, path[1:])):
                return {'status': 'ok', 'path': path}
        return super().plan(start, goal)
