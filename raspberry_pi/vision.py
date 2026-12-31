"""Image-only baseline perception. No Supervisor/recognition/scene-truth access."""
from __future__ import annotations
import math
import re
import cv2
import numpy as np


def parse_task(text):
    if isinstance(text,str) and text.count('+')==3:
        from .task_plan import competition_task
        return competition_task(text)['batches']
    if not isinstance(text,str) or re.fullmatch(r'[1-6]{3}\+[1-6]{3}',text) is None:
        raise ValueError('expected two three-colour batches from codes 1..6 separated by +')
    batches = [[int(v) for v in part] for part in text.split('+')]
    if any(len(set(part))!=3 for part in batches) or set(batches[0])!=set(batches[1]):
        raise ValueError('batches must contain the same three distinct colours')
    return batches


def decode_task(image, *, quarter_turn=False):
    detector=cv2.QRCodeDetector()
    text,corners,_=detector.detectAndDecode(image)
    if not text:
        # The official board is 80mm; at a distant read pose the short
        # experimental code can occupy only a few pixels per module. Upscale
        # the camera image for detector numerics, then map corners back.
        enlarged=cv2.resize(image,None,fx=2.,fy=2.,interpolation=cv2.INTER_CUBIC)
        text,corners,_=detector.detectAndDecode(enlarged)
        if corners is not None: corners=corners/2.
    if not text and quarter_turn:
        rotated = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
        text, corners, _ = detector.detectAndDecode(rotated)
        if corners is not None:
            # Map clockwise-rotated corner pixels back to the logged original.
            u, v = corners[...,0].copy(), corners[...,1].copy()
            corners[...,0], corners[...,1] = v, image.shape[0]-1-u
    if not text or corners is None: return None
    try:
        batches=parse_task(text)
        if text.count('+')==3:
            from .task_plan import competition_task
            task=competition_task(text)
        else:
            # Compatibility for archived experiments, explicitly not official.
            task={'text':text,'batches':batches,'roughing_slots':[[1,2,3],[1,2,3]],
                  'staging_slots':[[1,2,3],[1,2,3]],'format':'experimental-two-group'}
    except ValueError:
        return None
    return {**task,'corners_px':corners.reshape(-1,2).tolist()}


def _stack_cap(image, color_region, expected_radius):
    """Locate the circular top whose metric radius projects to the requested height."""
    expected_area = math.pi * expected_radius**2
    allowed_error = max(.75, .055 * expected_radius)
    shades, counts = np.unique(image[color_region > 0], axis=0, return_counts=True)
    best = None
    for index in np.argsort(-counts)[:10]:
        if counts[index] < .12 * expected_area:
            break
        shade = shades[index].astype(np.int16)
        for tolerance in (1, 0):
            lo = np.maximum(0, shade - tolerance).astype(np.uint8)
            hi = np.minimum(255, shade + tolerance).astype(np.uint8)
            uniform = cv2.inRange(image, lo, hi) & color_region
            n, labels, stats, centers = cv2.connectedComponentsWithStats(uniform)
            for label in range(1, n):
                area = int(stats[label, cv2.CC_STAT_AREA])
                if not .80 * expected_area <= area <= 1.25 * expected_area:
                    continue
                ys, xs = np.nonzero(labels == label)
                xy = np.column_stack((xs, ys)).astype(np.float32)
                center, radius = cv2.minEnclosingCircle(xy)
                relative_fill = area / (math.pi * radius**2)
                error = abs(expected_radius - radius)
                if error > allowed_error or relative_fill < .87:
                    continue
                score = error / expected_radius + abs(1. - relative_fill)
                if best is None or score < best[0]:
                    best = (score, center, area, float(radius))
    return best





# For a downward-looking pinhole camera, the nearer top of an upright part
# projects farther from the optical centre than its base. The rule diameters
# are 30 mm at the top and 50 mm at the base.
_CAP_TO_BASE_RADIUS = 30.0 / 50.0
_ANGLES = np.linspace(0, 2 * math.pi, 48, endpoint=False)
_DIRECTIONS = np.array([np.cos(_ANGLES), np.sin(_ANGLES)])
_LOG_BRIGHTNESS = np.rint(255 * np.log1p(np.arange(256)) / math.log(256)).astype(np.uint8)


def _silhouette_cap(contour, principal):
    """Fit the projected circular rims when the top extends beyond the base."""
    moments = cv2.moments(contour)
    centroid = np.array([moments['m10'], moments['m01']]) / moments['m00']
    radial = centroid - principal
    distance = np.linalg.norm(radial)
    if distance < 1:
        return None
    radial /= distance
    points = contour[:, 0, :].astype(float) - principal
    along = points @ radial
    base_radius = np.ptp(points @ np.array([-radial[1], radial[0]])) / 2
    base_distance = along.min() + base_radius
    if base_distance <= base_radius:
        return None

    # The projected top/base radii scale by their physical ratio times the
    # top/base image-centre distances. Their outermost edge gives the sum
    # of the projected top radius and its centre distance.
    top_distance = along.max() / (1 + _CAP_TO_BASE_RADIUS * base_radius / base_distance)
    radius = along.max() - top_distance
    if top_distance - base_distance < 0.5 * base_radius:
        return None
    projected = radial @ _DIRECTIONS
    model = np.maximum(top_distance * projected + radius, base_distance * projected + base_radius)
    observed = (points @ _DIRECTIONS).max(axis=0)
    if np.max(np.abs(observed - model)) > max(2., 0.10 * base_radius):
        return None
    return (principal + top_distance * radial).tolist(), float(radius)


def _shadow_caps(hsv, code, bounds, expected_radius, color_contours, *, dark_disc=False):
    """Use relative brightness edges and the two visible rims under uneven lighting."""
    color = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in bounds:
        color |= cv2.inRange(hsv, (low[0], low[1], max(8, low[2] // 4)), high)
    if dark_disc:
        # A logarithmic lookup and smoothing can remove a black rim whose
        # brightness differs from the shaded carrier by only a few counts.
        edges = cv2.Canny(hsv[:, :, 2], 4, 10)
    else:
        value = cv2.LUT(hsv[:, :, 2], _LOG_BRIGHTNESS)
        edges = cv2.Canny(cv2.GaussianBlur(value, (3, 3), 0.8), 17, 32)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    # Keep intact borders and also consider rims interrupted by a pixel-wide shadow edge.
    closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    joined, _ = cv2.findContours(closed, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    contours = list(contours) + list(joined) + list(color_contours)
    height, width = hsv.shape[:2]
    principal = np.array([(width - 1) / 2, (height - 1) / 2])
    for contour in contours:
        area = cv2.contourArea(contour)
        x, y, w, h = cv2.boundingRect(contour)
        if area < 80 or x < 2 or y < 2 or x + w >= width - 2 or y + h >= height - 2:
            continue
        if area < 0.94 * cv2.contourArea(cv2.convexHull(contour)):
            continue
        region = np.zeros((h, w), np.uint8)
        cv2.drawContours(region, [contour], -1, 255, -1, offset=(-x, -y))
        inside = cv2.erode(region, np.ones((3, 3), np.uint8)) > 0
        if not inside.any() or np.mean(color[y:y+h, x:x+w][inside]) < .90 * 255:
            continue
        fit = _silhouette_cap(contour, principal)
        if fit is None:
            continue
        center, radius = fit
        if expected_radius is not None and abs(radius - expected_radius) > max(.75, .055 * expected_radius):
            continue
        hit = {'code': code, 'center_px': center, 'box_px': [x, y, w, h], 'area_px': area,
               'top_area_px': round(math.pi * radius**2), 'method': 'rule_material_silhouette'}
        if expected_radius is not None:
            hit.update(expected_cap_radius_px=expected_radius, measured_cap_radius_px=radius)
        if dark_disc:
            hit['method'] = 'dark_carrier_silhouette'
        yield hit


def _paired_dark_rims(hsv, radius, depth):
    """Find a black rule workpiece by the projected cap and wider base on a grey carrier."""
    height, width = hsv.shape[:2]
    principal = np.array(((width - 1) / 2, (height - 1) / 2))
    # The 50 mm base collar occupies the lowest 8 mm of the 60 mm workpiece.
    perspective = depth / (depth + .052)
    base_radius = radius * (25 / 15) * perspective
    edges = cv2.Canny(hsv[..., 2], 4, 10)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    rims = []
    for contour in contours:
        center, measured = cv2.minEnclosingCircle(contour)
        if not .9 * radius <= measured <= 1.1 * base_radius:
            continue
        area = cv2.contourArea(contour)
        if area < .90 * math.pi * measured**2:
            continue
        m = cv2.moments(contour)
        center = np.array((m['m10'] / m['m00'], m['m01'] / m['m00']))
        rims.append((center, measured, area))
    detected = []
    for center, measured, area in rims:
        if abs(measured - radius) > max(1.5, .055 * radius):
            continue
        x, y = np.rint(center).astype(int)
        # Sample inside the cap, away from the rim and its antialiased boundary.
        r = max(1, int(radius * .55))
        if x < r or y < r or x + r >= width or y + r >= height:
            continue
        dark = cv2.inRange(hsv[y-r:y+r+1, x-r:x+r+1], (0, 0, 6), (180, 110, 65))
        if np.mean(dark) < .95 * 255:
            continue
        base = principal + (center - principal) * perspective
        if not any(abs(size - base_radius) <= max(2., .06 * base_radius)
                   and np.linalg.norm(point - base) <= max(2., .06 * radius)
                   for point, size, _ in rims):
            continue
        if any(np.linalg.norm(center - other) <= 2. for other in detected):
            continue
        detected.append(center)
        yield {'code': 5, 'center_px': center.tolist(), 'method': 'paired_dark_rims',
               'top_area_px': area, 'area_px': math.pi * base_radius**2,
               'expected_cap_radius_px': radius, 'measured_cap_radius_px': measured}


def dark_carrier_caps(image, expected_radius, *, cap_depth_m=None):
    """Use the rule-sized silhouette and low saturation to recover dark material."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    if cap_depth_m is not None:
        if not math.isfinite(cap_depth_m) or cap_depth_m <= 0:
            raise ValueError('invalid cap depth')
        paired = list(_paired_dark_rims(hsv, expected_radius, cap_depth_m))
        if paired:
            yield from paired
            return
    bounds = [((0, 0, 12), (180, 110, 65))]
    intact = list(_shadow_caps(hsv, 5, bounds, expected_radius, (), dark_disc=True))
    if intact:
        yield from intact
        return
    yield from _broken_dark_cap(hsv, expected_radius)


def _broken_dark_cap(hsv, radius):
    """Recover one physically sized dark cap using independently visible top and base arcs."""
    value = hsv[:, :, 2]
    height, width = value.shape
    principal = np.array([(width-1)/2, (height-1)/2])
    # This fixture's downward wrist has 1.3 rad horizontal FOV. The top and
    # bottom discs are separated by 60 mm; their physical radii are 15/25 mm.
    camera_height = .015 * width / (2 * math.tan(1.3/2) * radius)
    perspective = camera_height / (camera_height + .060)
    base_radius = radius * (25/15) * perspective
    slack = max(.75, .055*radius)
    proposals = cv2.HoughCircles(value, cv2.HOUGH_GRADIENT, dp=1, minDist=radius,
                                 param1=10, param2=12, minRadius=max(1,math.floor(radius-slack-1)),
                                 maxRadius=math.ceil(radius+slack+1))
    if proposals is None:
        return
    edges = cv2.Canny(value, 4, 10)
    distance = cv2.distanceTransform(255-edges, cv2.DIST_L2, 5)
    dark = cv2.inRange(hsv, (0,0,8), (180,110,65))
    theta = np.arange(36) * math.tau/36
    rays = np.column_stack((np.cos(theta), np.sin(theta)))
    matches = []
    for x, y, measured in proposals[0]:
        centre = np.array([x,y], dtype=float)
        base = principal + (centre-principal) * perspective
        if abs(measured-radius)>slack or np.linalg.norm(centre-base)<.5*radius:
            continue
        top_points = np.rint(centre + radius*rays).astype(int)
        base_points = np.rint(base + base_radius*rays).astype(int)
        bounds = np.vstack((top_points,base_points))
        (x0,y0),(x1,y1) = bounds.min(axis=0), bounds.max(axis=0)
        if x0 < 2 or y0 < 2 or x1 >= width-2 or y1 >= height-2:
            continue
        yy,xx = np.ogrid[y0:y1+1, x0:x1+1]
        cap_interior = (xx-x)**2 + (yy-y)**2 < (.85*radius)**2
        if np.mean(dark[y0:y1+1,x0:x1+1][cap_interior]) < .90*255:
            continue
        support = distance[top_points[:,1],top_points[:,0]] <= 1.5
        # Require at least 270 degrees in total, distributed around the cap.
        if support.sum()<27 or min(support.reshape(4,9).sum(axis=1))<4:
            continue
        # Only the base arc on the principal-point side is guaranteed visible.
        near = rays @ (centre-principal) <= 0
        base_support = distance[base_points[:,1],base_points[:,0]] <= 1.5
        if np.mean(base_support[near]) < .80:
            continue
        matches.append({'code':5, 'center_px':centre.tolist(), 'area_px':round(math.pi*base_radius**2),
                        'box_px':[int(x0),int(y0),int(x1-x0+1),int(y1-y0+1)],
                        'top_area_px':round(math.pi*radius**2), 'method':'dark_carrier_silhouette',
                        'expected_cap_radius_px':radius, 'measured_cap_radius_px':float(measured),
                        'observed_cap_sectors':int(support.sum()),
                        'observed_visible_base_sectors':int(base_support[near].sum())})
        if len(matches)>1:
            return
    yield from matches


def detect_blocks(image, code, *, expected_cap_radius_px=None):
    if expected_cap_radius_px is not None and (not math.isfinite(expected_cap_radius_px) or expected_cap_radius_px <= 0):
        raise ValueError("invalid expected cap radius")
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    bounds={1:[((0,130,45),(8,255,255)),((170,130,45),(180,255,255))],
            2:[((18,140,60),(38,255,255))],3:[((110,140,40),(135,255,255))],
            4:[((40,120,35),(85,255,255))],5:[((0,0,12),(180,110,65))],
            6:[((85,110,80),(109,175,255))]}
    if code not in bounds: raise ValueError('unknown colour')
    mask=np.zeros(hsv.shape[:2],dtype=np.uint8)
    for low,high in bounds[code]: mask |= cv2.inRange(hsv,np.array(low),np.array(high))
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    result=[]
    for contour in contours:
        area=cv2.contourArea(contour)
        if area<80: continue
        x,y,w,h=cv2.boundingRect(contour)
        if x<2 or y<2 or x+w>=image.shape[1]-2 or y+h>=image.shape[0]-2: continue
        if expected_cap_radius_px is not None:
            region = np.zeros((h, w), np.uint8)
            cv2.drawContours(region, [contour], -1, 255, -1, offset=(-x, -y))
            region &= mask[y:y+h, x:x+w]
            hit = _stack_cap(image[y:y+h, x:x+w], region, expected_cap_radius_px)
            if hit is not None:
                _, (cx, cy), cap_area, measured_radius = hit
                result.append({'code': code, 'center_px': [x+cx, y+cy], 'area_px': area,
                               'top_area_px': cap_area, 'box_px': [x, y, w, h],
                               'expected_cap_radius_px': expected_cap_radius_px,
                               'measured_cap_radius_px': measured_radius})
            continue
        rect=cv2.minAreaRect(contour)
        rw,rh=rect[1]
        # Measure silhouette solidity in its own rotated bounding rectangle.
        if min(rw,rh)<1 or not .45<=rw/rh<=2.2 or area/(rw*rh)<.65: continue
        component=np.zeros(mask.shape,dtype=np.uint8)
        cv2.drawContours(component,[contour],-1,255,-1)
        # The horizontal cap forms a flat colour patch. A brightness-only mask
        # can also select a bright conical wall when the wrist faces the light.
        roi = image[y:y+h, x:x+w]
        selected = (component[y:y+h, x:x+w] > 0) & (mask[y:y+h, x:x+w] > 0)
        shades, counts = np.unique(roi[selected], axis=0, return_counts=True)
        mode = shades[counts.argmax()].astype(np.int16)
        face = np.zeros(mask.shape, dtype=bool)
        face[y:y+h, x:x+w] = np.max(np.abs(roi.astype(np.int16)-mode), axis=2) <= 1
        top=((component>0)&(mask>0)&face).astype(np.uint8)
        if top.sum()<area*.3: continue
        if code == 5:
            # The largest inscribed disk localizes the circular, narrow cap even
            # where an adjoining sidewall has the same quantized dark shade.
            patch = np.pad(top[y:y+h, x:x+w], 1)
            dist = cv2.distanceTransform(patch, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
            core = (dist >= dist.max() - 0.5).astype(np.uint8)[1:-1, 1:-1]
            local = cv2.moments(core, binaryImage=True)
            center = [x+local['m10']/local['m00'], y+local['m01']/local['m00']]
        else:
            moments=cv2.moments(top,binaryImage=True)
            center=[moments['m10']/moments['m00'], moments['m01']/moments['m00']]

        result.append({'code':code,'center_px':center,
                       'area_px':area,'top_area_px':int(top.sum()),'box_px':[x,y,w,h]})

    for hit in _shadow_caps(hsv, code, bounds[code], expected_cap_radius_px, contours):
        x, y, w, h = hit['box_px']
        for index, previous in enumerate(result):
            cx, cy = previous['center_px']
            if x <= cx < x + w and y <= cy < y + h:
                # A shadow may leave the uniformly lit sidewall as the largest
                # colour patch. Retain agreeing cap observations.
                if math.dist(previous['center_px'], hit['center_px']) > 2:
                    result[index] = hit
                break
        else:
            result.append(hit)

    return sorted(result,key=lambda v:-v['area_px'])
