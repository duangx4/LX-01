"""Observation-only lidar obstacle memory for the static arena.

No scene nodes, obstacle truth, or Supervisor APIs are accepted here. Position
is supplied by encoder odometry. This is conservative hit memory, not SLAM.
"""
from __future__ import annotations
import math
from ..arena.layout import Obstacle


def decode_scan(points, ranges, *, expected=720, min_range=.02, max_range=2.5, allow_unknown=False):
    """Webots no-return cloud may contain signed inf/NaN XYZ.

    +inf is simulator no-return. Optional zero denotes an unknown/blind ray;
    its XYZ is discarded, but Coverage keeps zero as blocked, never free.
    Other finite ranges with invalid XYZ are faults.
    """
    if len(points)!=expected or len(ranges)!=expected: raise ValueError('scan_length')
    output = []
    for point,distance in zip(points,ranges):
        if distance == math.inf or (allow_unknown and distance == 0):
            output.append((math.inf,math.inf,math.inf))
        elif not math.isfinite(distance) or distance < min_range or distance > max_range:
            raise ValueError('invalid_range')
        elif len(point)!=3 or not all(math.isfinite(v) for v in point):
            raise ValueError('invalid_point')
        elif abs(math.sqrt(sum(v*v for v in point))-distance)>.002:
            raise ValueError('inconsistent_point_range')
        else: output.append(tuple(point))
    return output


def fit_circle(points):
    """Least-squares circle in centred coordinates; reject flat/noisy shapes."""
    if len(points)<4: return None
    mx=sum(x for x,y in points)/len(points)
    my=sum(y for x,y in points)/len(points)
    q=[(x-mx,y-my) for x,y in points]
    matrix=[[sum(x*x for x,y in q),sum(x*y for x,y in q),sum(x for x,y in q)],
            [sum(x*y for x,y in q),sum(y*y for x,y in q),sum(y for x,y in q)],
            [sum(x for x,y in q),sum(y for x,y in q),len(q)]]
    rhs=[-sum(x*(x*x+y*y) for x,y in q),-sum(y*(x*x+y*y) for x,y in q),-sum(x*x+y*y for x,y in q)]
    for i in range(3):
        pivot=max(range(i,3),key=lambda j:abs(matrix[j][i]))
        matrix[i],matrix[pivot]=matrix[pivot],matrix[i]
        rhs[i],rhs[pivot]=rhs[pivot],rhs[i]
        if abs(matrix[i][i])<1e-10: return None
        scale=matrix[i][i]
        matrix[i]=[v/scale for v in matrix[i]]; rhs[i]/=scale
        for j in range(3):
            if j==i: continue
            scale=matrix[j][i]
            matrix[j]=[a-scale*b for a,b in zip(matrix[j],matrix[i])]
            rhs[j]-=scale*rhs[i]
    cx,cy=-rhs[0]/2,-rhs[1]/2
    r2=cx*cx+cy*cy-rhs[2]
    if r2<=0: return None
    radius=math.sqrt(r2)
    if not .015<=radius<=.035: return None
    if max(abs(math.hypot(x-cx,y-cy)-radius) for x,y in q)>.002: return None
    return mx+cx,my+cy,radius


class ScanMap:
    def __init__(self, *, offset=(.155,0.), useful_range=.55, stale_after_s=.25, field_half=None,known_discs=(),known_rects=()):
        self.offset = offset
        self.useful_range, self.stale_after_s = useful_range, stale_after_s
        if field_half is not None and (not math.isfinite(field_half) or field_half <= 0):
            raise ValueError('invalid field boundary')
        self.field_half = field_half
        self.known_discs=tuple(known_discs)
        self.known_rects=tuple(known_rects)
        if any(len(r)!=4 or not all(math.isfinite(v) for v in r) or r[0]>=r[2] or r[1]>=r[3] for r in self.known_rects):
            raise ValueError("invalid known exclusion zone")
        if any(len(d)!=3 or not all(math.isfinite(v) for v in d) or d[2]<=0 for d in self.known_discs):
            raise ValueError("invalid known disc geometry")
        self.cells = {}
        self.circle_cells = set()
        self.circle_radii = {}
        self.last_time = None
        self.fault = 'missing_scan'
        self.frames = 0

    def ingest(self, points, pose, timestamp, params, *, offset=None, allow_same_timestamp=False,sensor_yaw=0.):
        """XYZ sensor-local point cloud; all +inf is valid no-return.

        Fit compact circular contours first; a fitted circle gets 8mm extra
        radius (includes <=7.1mm centre quantisation). Sparse/flat returns use
        40mm cells with 80mm disks under a 50mm object-depth assumption. No
        observations are removed as free space: this is static hit memory.
        """
        if (len(pose)!=3 or not all(math.isfinite(v) for v in (*pose,timestamp,sensor_yaw)) or
                self.last_time is not None and (timestamp < self.last_time or
                    (timestamp == self.last_time and not allow_same_timestamp))):
            self.fault = 'invalid_timestamp'
            return False
        if not points:
            self.fault = 'empty_scan'
            return False
        sensor_offset = self.offset if offset is None else offset
        hits = []
        for point in points:
            if len(point)!=3 or any(math.isnan(v) or v == -math.inf for v in point):
                self.fault = 'invalid_scan'
                return False
            if not all(math.isfinite(v) for v in point): continue
            x,y,z = point
            distance = math.sqrt(x*x+y*y+z*z)
            if not .02 <= distance <= self.useful_range or abs(z)>.02: continue
            cs,ss=math.cos(sensor_yaw),math.sin(sensor_yaw)
            bx,by = cs*x-ss*y+sensor_offset[0],ss*x+cs*y+sensor_offset[1]
            if abs(bx) <= params['length_m']/2+.01 and abs(by) <= params['width_m']/2+.01:
                continue  # Chassis/axle returns, not a world obstacle.
            c,s = math.cos(pose[2]), math.sin(pose[2])
            wx,wy = pose[0]+c*bx-s*by, pose[1]+s*bx+c*by
            # The body planner already excludes these rule-defined station
            # rectangles. Raw scans still block free-space observations.
            if any(x0<=wx<=x1 and y0<=wy<=y1 for x0,y0,x1,y1 in self.known_rects):
                continue
            # Known rule fixtures already have exact collision geometry. Do
            # not duplicate their measured surfaces as 80mm unknown disks.
            # This affects hit memory only; raw rays still limit Coverage.
            if any(abs(math.hypot(wx-cx,wy-cy)-radius)<.006 for cx,cy,radius in self.known_discs):
                continue
            # The competition field boundary is known rule geometry.  A
            # horizontal lidar mounted above the wall can return the wall's
            # outside face; it must not become a false unknown obstacle inside
            # the map.  Objects used for navigation remain inside the field.
            if self.field_half is not None and (
                    abs(wx) > self.field_half + .01 or abs(wy) > self.field_half + .01):
                continue
            # Sparse views of an already fitted pillar must not create a
            # second, much larger fallback obstacle over the same surface.
            if any(abs(math.hypot(wx-self.cells[key][0],wy-self.cells[key][1])-
                       (self.circle_radii[key]-.008)) < .012 for key in self.circle_cells):
                continue
            hits.append((wx,wy))
        clusters=[]
        for hit in hits:
            if clusters and math.dist(clusters[-1][-1],hit)<.04: clusters[-1].append(hit)
            else: clusters.append([hit])
        if len(clusters)>1 and math.dist(clusters[0][0],clusters[-1][-1])<.04:
            clusters[0]=clusters[-1]+clusters[0]; clusters.pop()
        updates={}
        circles=set()
        radii={}
        for cluster in clusters:
            fitted=fit_circle(cluster)
            if fitted is not None:
                x,y,r=fitted
                key=('circle',round(x/.01),round(y/.01))
                updates[key]=(key[1]*.01,key[2]*.01)
                circles.add(key)
                radii[key]=max(self.circle_radii.get(key,0),r+.008)
            else:
                for wx,wy in cluster:
                    key=(math.floor(wx/.04),math.floor(wy/.04))
                    updates[key]=((key[0]+.5)*.04,(key[1]+.5)*.04)
        if len(set(self.cells).union(updates)) > 1024:
            self.fault = 'map_capacity'
            return False
        self.cells.update(updates)
        self.circle_cells.update(circles)
        self.circle_radii.update(radii)
        self.last_time, self.fault = timestamp, None
        self.frames += 1
        return True

    def healthy(self, now):
        return (self.fault is None and self.last_time is not None and
                math.isfinite(now) and 0 <= now-self.last_time <= self.stale_after_s)

    def obstacles(self):
        return tuple(Obstacle(i,x,y,self.circle_radii[key] if key in self.circle_cells else .08,.1,0)
                     for i,(key,(x,y)) in enumerate(sorted(self.cells.items(),key=lambda item:str(item[0]))))
