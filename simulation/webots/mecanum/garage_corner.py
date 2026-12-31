"""Two-exposure garage edge fixes from a parked, raised wrist camera."""
import math
from statistics import median

import cv2
import numpy as np

from .floor_localization import BANDS, FloorLocalization
from .vision import project_down


def edge_observations(image, fov, joints, prior, bounds):
    """Look only for blue on the interior side and grey floor on the exterior."""
    height, width = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, *BANDS['start'])
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cosine, sine = math.cos(prior[2]), math.sin(prior[2])

    def world(pixel):
        x, y = project_down(pixel, width, height, fov, joints['yaw'], .06+joints['reach'],
                            .18+joints['lift'], .0006)
        return [prior[0]+cosine*x-sine*y, prior[1]+sine*x+cosine*y]

    edges = []
    for contour in contours:
        if cv2.contourArea(contour) < 500:
            continue
        polygon = cv2.approxPolyDP(contour, 1.5, True).reshape(-1, 2)
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
            ends = [world(a), world(b)]
            candidates = [[], []]
            FloorLocalization._match_edge(ends, [bounds], candidates)
            for axis, matches in enumerate(candidates):
                if not matches:
                    continue
                span, delta = matches[0]
                measured = (ends[0][axis] + ends[1][axis])/2
                if abs(measured + delta - bounds[axis]) > 1e-7:
                    continue  # Only the two interior faces of the top blue zone.
                normal = np.array([float(a[1]-b[1]), float(b[0]-a[0])])
                normal *= 5./np.linalg.norm(normal)
                if world(a + normal)[axis] < ends[0][axis]:
                    normal *= -1.
                good = 0
                for f in (.2,.35,.5,.65,.8):
                    mid = a + (b-a)*f
                    inside, outside = (np.rint(mid + sign*normal).astype(int) for sign in (1,-1))
                    if any(not (0 <= u < width and 0 <= v < height) for u,v in (inside,outside)):
                        continue
                    u,v = outside
                    # In the shaded wrist frames grey floor reached S=48 while
                    # the adjacent blue paint stayed above 138. Require both a
                    # muted exterior and a local saturation step across the edge.
                    inner_s = int(hsv[inside[1],inside[0],1])
                    outer_s = int(hsv[v,u,1])
                    if (mask[inside[1],inside[0]] and outer_s <= 70
                            and inner_s - outer_s >= 60 and hsv[v,u,2] > 50):
                        good += 1
                if good >= 4:
                    edges.append({'axis':axis, 'pixels':[a.tolist(), b.tolist()], 'world':ends,
                                  'span_m':float(span), 'delta_m':float(delta)})
    return edges


def axis_fixes(frames):
    """Require repeated independent exposures at the same settled viewpoint."""
    fix = {}
    for axis in range(2):
        values = []
        for frame in frames:
            candidates = [e for e in frame['edges'] if e['axis'] == axis]
            if candidates and max(e['delta_m'] for e in candidates)-min(e['delta_m'] for e in candidates) <= .004:
                values.append(max(candidates, key=lambda e:e['span_m'])['delta_m'])
        if len(values) >= 2 and max(values)-min(values) <= .003:
            fix[axis] = median(values)
    return fix


def camera_target(episode, world_xy):
    """Place the lens above the point with the known 160 mm wrist offset."""
    arm = episode.arm
    x, y = episode.body_point(world_xy)
    radius = min(.42, max(.06, math.sqrt(max(0., x*x+y*y-.16**2))))
    yaw = math.remainder(math.atan2(y,x)-math.atan2(.16,radius), math.tau)
    arm.move(yaw=yaw, reach=radius-.06, lift=.12)


def observe_garage(episode, route, location):
    arm, rig = episode.arm, episode.rig
    rect = next(r for r in rig.layout.start_stop_zones if r.id == 'start_top')
    xmin, ymin, _, _ = rect.bounds
    known = {axis for visit in route.get('garage_views',[]) for axis in visit['applied_axes']}
    views = ((xmin+.03, ymin+.025),) if location == 'west' else (None, (xmin+.11, ymin-.03))
    for view, target in enumerate(views):
        if target is not None:
            camera_target(episode,target)
        requested = rig.s.getTime()
        prior = tuple(episode.odo.pose)
        frames = []
        fov = arm.camera.getFov()
        for _ in range(8):
            episode.tick()
            frame = arm.wrist_frame(requested + 1e-7)
            if frame is None:
                continue
            exposure, image, joints = frame
            if frames and exposure <= frames[-1]['exposure_s']:
                continue
            name = f'images/garage_{location}_{view}_{len(frames)}.png'
            if not cv2.imwrite(str(rig.run_dir/name),image):
                raise RuntimeError('garage_image_write_failed')
            frames.append({'image':name, 'exposure_s':exposure, 'received_s':rig.s.getTime(), 'joints':joints,
                           'edges':edge_observations(image,fov,joints,prior,rect.bounds)})
            if len(frames) == 3:
                break
        axes = axis_fixes(frames)
        before = tuple(episode.odo.pose)
        episode.odo.pose = (before[0]+axes.get(0,0.), before[1]+axes.get(1,0.), before[2])
        visit = {'site':location, 'requested_s':requested, 'applied_s':rig.s.getTime(), 'prior':prior,
                 'before':before, 'after':episode.odo.pose, 'fov':fov, 'frames':frames,
                 'applied_axes':sorted(axes)}
        route.setdefault('garage_views',[]).append(visit)
        known.update(axes)
        if location == 'west' or (len(known)==2 and axes):
            break
    arm.stow()
    q = arm.readings()
    if q['reach']>.001 or abs(q['yaw']+math.pi/6)>.003 or q['lift']<.11 or arm.latch.isLocked():
        raise RuntimeError('garage_travel_interlock')
    if location == 'entrance' and len(known) != 2:
        raise RuntimeError('garage_reference_incomplete')


def audit_garage(folder, result, truth, wheels, layout):
    rect = next(r for r in layout.start_stop_zones if r.id == 'start_top')
    visits = [v for route in result.get('routes',[]) for v in route.get('garage_views',[])]
    verified = bool(visits)
    seen = set()
    errors = []
    sites = [v['site'] for v in visits]
    verified &= sites in (['west','entrance'], ['west','entrance','entrance'])
    return_stops = [r for r in result.get('station_lidar',{}).get('stops',[])
                    if r['station']=='return_route' and r['accepted']]
    verified &= len(return_stops)==1 and bool(visits) and return_stops[0]['time_s'] < visits[0]['requested_s']
    for visit in visits:
        replay = []
        last = visit['requested_s']
        for frame in visit['frames']:
            capture = frame['exposure_s']
            verified &= last < capture <= frame['received_s'] and frame['received_s']-capture <= .128001
            last = capture
            image = cv2.imread(str(folder/frame['image']))
            if image is None:
                return False, errors
            edges = edge_observations(image,visit['fov'],frame['joints'],visit['prior'],rect.bounds)
            verified &= edges == frame['edges']
            replay.append({'edges':edges})
        t0 = round(visit['requested_s'],7)
        t1 = round(visit['applied_s'],7)
        window = [round(t0+i*.032,7) for i in range(round((t1-t0)/.032)+1)]
        verified &= all(t in wheels and t in truth and truth[t]['state']=='return_route' and
                        all(abs(float(wheels[t][k]))<1e-9 for k in ('cmd_vx','cmd_vy','cmd_wz')) and
                        all(abs(float(wheels[t][f'measured_{w}_rad_s'])) <= .05 for w in ('fl','fr','rl','rr'))
                        for t in window)
        if t1 not in truth:
            return False, errors
        fix = axis_fixes(replay)
        expected = [visit['before'][i]+fix.get(i,0.) for i in range(2)]
        verified &= sorted(fix)==visit['applied_axes'] and math.dist(expected,visit['after'][:2])<1e-8
        verified &= visit['after'][2] == visit['before'][2]
        seen.update(fix)
        errors += [abs(truth[t1]['base_position'][i]-expected[i]) for i in fix]
    return bool(verified and seen=={0,1} and max(errors, default=1.) <= .008), errors
