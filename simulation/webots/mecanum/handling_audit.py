"""Independent read-only audit of a completed handling run and its raw artifacts.

Usage: python -m simulation.webots.mecanum.handling_audit <run-directory>
Writes nothing into the run. JSON report goes to stdout, nonzero on failure.
"""
from __future__ import annotations
import csv
import hashlib
import json
import math
import re
from pathlib import Path
import sys
from .scene import fixture_layout
from .vision import dark_carrier_caps,decode_task,detect_blocks,project_down
import cv2

ROOT=Path(__file__).resolve().parents[3]


def audit_raw_windows(folder,judge,transitions,physical_ids, *, reuse_window=False):
    """Replay camera learner; compare observations and pickup to truth offline."""
    from .raw_window import MotionWindow
    trace=[json.loads(line) for line in (folder/'raw_motion_observations.jsonl').read_text().splitlines()]
    authorizations=[json.loads(line) for line in (folder/'raw_descent_authorizations.jsonl').read_text().splitlines()]
    frames={round(f['time_s'],7):f for f in judge}
    learner=MotionWindow(reuse_window=reuse_window);replay=bool(trace);images_ok=True;image_count=0
    previous_target = None
    group_images = {}
    max_observation_error=0.;max_tracking_error=0.;permits=[]
    for row in trace:
        if row['reset']:
            target = (frames[round(row['time_s'],7)]['batch'], row['code'])
            same_carrier = previous_target and target[0]==previous_target[0] and target[1]!=previous_target[1]
            learner.start_target(same_carrier=same_carrier)
            previous_target = target
            group_images.clear()
        observation=row['observation'];now=row['time_s']
        capture = observation['time_s'] if observation else now
        if row.get('exposure_clock') and observation is None:
            learner.reset_observation()
            status = learner.status(now)
        else:
            status = learner.observe(capture, observation['body_xy_m'] if observation else None)
        permit=learner.permit(now)
        replay=replay and status==row['status'] and bool(permit)==row['permit']
        if permit:permits.append(row)
        if observation:
            frame=frames[round(capture,7)];base=frame['base_position'];basis=frame['base_orientation']
            code=row['code']+6*(frame['batch']-1)
            p=frame['blocks'][str(code)]['position'];delta=[p[r]-base[r] for r in range(3)]
            truth_xy=[sum(delta[r]*basis[r*3+c] for r in range(3)) for c in range(2)]
            error=math.dist(observation['body_xy_m'],truth_xy)
            max_tracking_error=max(max_tracking_error,error)
            # Moving/occluded silhouettes are only a motion signal. Only an
            # accepted stop observation becomes a grasp aim candidate.
            if permit:max_observation_error=max(max_observation_error,error)
            if observation.get('image'):
                images_ok=images_ok and replay_image(observation,row['code'])
                image_count+=1
                group_images[capture] = observation['joint_state']
        if permit and 'shared_dwell_start_s' in permit:
            exposures = permit['target_frame_times_s']
            if not all(t in group_images for t in exposures):
                images_ok = False
            else:
                first = group_images[exposures[0]]
                for t in exposures:
                    q = group_images[t]
                    images_ok &= (abs(q['yaw']-first['yaw']) <= .002 and
                                  abs(q['lift']-first['lift']) <= .0007 and
                                  abs(q['reach']-first['reach']) <= .0007)
    actual_rotation=sum(abs(math.atan2(math.sin(math.atan2(b['turntable_orientation'][3],b['turntable_orientation'][0])-math.atan2(a['turntable_orientation'][3],a['turntable_orientation'][0])),
                                      math.cos(math.atan2(b['turntable_orientation'][3],b['turntable_orientation'][0])-math.atan2(a['turntable_orientation'][3],a['turntable_orientation'][0]))))
                        for a,b in zip(judge,judge[1:]))
    dwell_ok=authorization_ok=True;max_blind_age=0.
    for code in physical_ids:
        attaches=[t for t in transitions if t['code']==code and t['action']=='attach']
        if not attaches:dwell_ok=authorization_ok=False;continue
        time=attaches[0]['time_s'];colour=(code-1)%6+1
        matching=[a for a in authorizations if a['code']==colour and a['after']['time_s']<=time]
        if not matching:authorization_ok=False;continue
        auth=matching[-1];age=time-auth['after']['time_s'];max_blind_age=max(max_blind_age,age)
        matching_permits=[p for p in permits if p['code']==colour and p['status']['deadline_s']==auth['deadline_s']
                          and p['time_s'] <= auth['before']['time_s']
                          and frames[round(p['time_s'],7)]['batch'] == frames[round(time,7)]['batch']]
        authorization_ok=authorization_ok and bool(matching_permits) and 0<=age<=2.5 and time<auth['deadline_s']
        authorization_ok=authorization_ok and auth['remaining_s']>=2.5 and math.dist(auth['before']['body_xy_m'],auth['after']['body_xy_m'])<=.0008
        authorization_ok=authorization_ok and auth['after']['time_s']-auth['before']['time_s']>=.128
        authorization_ok=authorization_ok and all(replay_image(auth[key],colour) for key in ('before','after','aim_observation'))
        history=[f for f in judge if time-.256<=f['time_s']<=time]
        if len(history)<8:dwell_ok=False;continue
        yaw=[math.atan2(f['turntable_orientation'][3],f['turntable_orientation'][0]) for f in history]
        dwell_ok=dwell_ok and all(abs(math.atan2(math.sin(y-yaw[0]),math.cos(y-yaw[0])))<1e-8 for y in yaw)
    checks={'raw_window_learner_replays':replay and bool(permits),
            'raw_motion_images_and_projection_replay':images_ok and image_count>=3,
            # Rotation and occlusion can shift a detected image centroid by a
            # few millimetres; the same-view motion gate remains 0.8mm. Keep a
            # bounded 12mm truth comparison for this image-only diagnostic.
            'raw_image_positions_match_independent_truth':max_observation_error<.012,
            'raw_carrier_actually_rotated':actual_rotation>2*math.pi,
            'raw_first_grasps_in_actual_dwell':dwell_ok,
            'raw_descent_authorized_and_before_deadline':authorization_ok}
    return checks,{'observation_rows':len(trace),'saved_images_replayed':image_count,
                   'permits':len(permits),'descent_authorizations':len(authorizations),
                   'max_observation_truth_error_m':max_observation_error,
                   'max_tracking_silhouette_truth_error_m':max_tracking_error,
                   'actual_rotation_radians':actual_rotation,'max_final_blind_age_s':max_blind_age}


def replay_image(observation,code):
    image=cv2.imread(observation['image'])
    if image is None:return False
    radius_px = observation.get("expected_cap_radius_px")
    if radius_px is not None:
        camera_z = .18 + observation["joint_state"]["lift"] + .25
        focal = image.shape[1] / (2 * math.tan(1.3 / 2))
        if abs(radius_px - .015*focal/(camera_z-observation["plane_z_m"])) > 1e-6:
            return False
    if observation['detection'].get('method') == 'dark_carrier_silhouette':
        if code != 5 or observation['plane_z_m'] != .15:
            return False
        height = .18 + observation['joint_state']['lift'] + .25 - observation['plane_z_m']
        radius = .015 * image.shape[1] / (2 * math.tan(1.3 / 2) * height)
        hits = dark_carrier_caps(image, radius)
    else:
        hits=detect_blocks(image,code,expected_cap_radius_px=radius_px)
    matches=[hit for hit in hits if math.dist(hit['center_px'],observation['detection']['center_px'])<1e-6]
    if not matches:return False
    q=observation['joint_state']
    point=project_down(matches[0]['center_px'],image.shape[1],image.shape[0],1.3,
        q['yaw'],.06+q['reach'],.18+q['lift'],observation['plane_z_m'])
    return math.dist(point,observation['body_xy_m'])<1e-9


def archived_payload_profile(world):
    """Read the carried material from the saved world, including pre-2027 cube runs."""
    first = re.search(r"\bDEF\s+TASK_BLOCK_\d+\s+Solid\s*\{", world)
    if first is None:
        raise ValueError("archived handling world contains no task material")
    visual = world[first.end():].split("boundingObject", 1)[0]
    if re.search(r"\bgeometry\s+Box\s*\{", visual):
        match = re.search(r"\bsize\s+([^}]+)", visual)
        sides = tuple(map(float, match.group(1).split()))
        if len(sides) != 3 or min(sides) <= 0 or max(sides) != min(sides):
            raise ValueError("unsupported archived box dimensions")
        return "legacy_cube", sides[0], ()
    points = re.search(r"\bpoint\s*\[([^]]+)\]", visual)
    if "IndexedFaceSet" not in visual or points is None:
        raise ValueError("unrecognized archived material geometry")
    coords = [float(s) for s in points.group(1).replace(",", " ").split()]
    rings = {}
    for x, y, z in zip(coords[::3], coords[1::3], coords[2::3]):
        rings[z] = max(rings.get(z, 0.), math.hypot(x, y))
    rings = tuple(sorted(rings.items()))
    if len(rings) != 4:
        raise ValueError("expected four cross sections in the 2027 preliminary material")
    height = rings[-1][0] - rings[0][0]
    expected = ((-30, 25), (-22, 25), (22, 15), (30, 15))
    for (z, radius), (z_mm, r_mm) in zip(rings, expected):
        if height <= 0 or abs(z-z_mm*height/60) > 1e-8 or abs(radius-r_mm*height/60) > 1e-8:
            raise ValueError("archived material differs from the Figure 5 profile")
    return "preliminary_2027_fig5", height, rings


def directional_extent(orientation, direction, rings):
    """Support of tilted circular sections, relative to the solid origin, along a unit vector."""
    axial = sum(orientation[3*r+2]*direction[r] for r in range(3))
    radial = math.sqrt(max(0., 1.-axial*axial))
    return max(z*axial + radius*radial for z, radius in rings)


def payload_extents(block, base, basis, height, rings):
    offset = [value-origin for value, origin in zip(block['position'], base)]
    orientation = block['orientation']
    extents = []
    for column in (0, 1):
        axis = basis[column::3]
        centre = sum(v*d for v, d in zip(offset, axis))
        if rings:
            forward = directional_extent(orientation, axis, rings)
            back = directional_extent(orientation, [-d for d in axis], rings)
            extents.append(max(centre + forward, -centre + back))
        else:
            # Historical audits used the four corners of the cube's mid-height section.
            edge_projections = [sum(orientation[3*r+i]*axis[r] for r in range(3)) for i in (0, 1)]
            extents.append(abs(centre) + height/2 * sum(map(abs, edge_projections)))
    return extents


def payload_pair_gap(a, b, height, rings):
    """Certified horizontal gap along the centres' line; exact for upright round materials."""
    dx = b['position'][0] - a['position'][0]
    dy = b['position'][1] - a['position'][1]
    distance = math.hypot(dx, dy)
    if not rings:
        return distance, distance - math.sqrt(2) * height
    axis = (dx/distance, dy/distance, 0.) if distance else (1., 0., 0.)
    toward_b = directional_extent(a['orientation'], axis, rings)
    toward_a = directional_extent(b['orientation'], [-d for d in axis], rings)
    return distance, distance - toward_b - toward_a


def audit(folder):
    folder=Path(folder).resolve()
    meta=json.loads((folder/'run_meta.json').read_text(encoding='utf-8'))
    result=json.loads((folder/'handling_result.json').read_text(encoding='utf-8'))
    scene=json.loads((folder/'mecanum/scene.json').read_text(encoding='utf-8'))
    judge=json.loads((folder/'handling_judge.json').read_text(encoding='utf-8'))
    rows=list(csv.DictReader((folder/'trajectory.csv').open(encoding='utf-8',newline='')))
    events=[json.loads(line) for line in (folder/'handling_events.jsonl').read_text().splitlines()]
    from .timing import summarize
    from .referee import evaluate
    from .bridge_replay import replay_log
    computed_timing=summarize(events,events[-1]["time_s"])
    limit=result.get("referee",{}).get("time_limit_s")
    computed_referee=evaluate({**result,"timing":computed_timing},time_limit_s=limit)
    replay=replay_log(folder/"bridge_frames.jsonl")
    image=cv2.imread(str(folder/'images/task_qr.png'))
    task=decode_task(image, quarter_turn=scene.get('handling', {}).get('motion_profile', {}).get('qr_quarter_turn', False)) if image is not None else None
    items=result['items_requested']
    batches=result.get('batches_requested',1)
    orders=[part[:items] for part in task['batches'][:batches]] if task else []
    expected=[code for order in orders for code in order]
    material_codes=scene['handling'].get('object_ids',scene['handling'].get('material_codes',(1,2,3)))
    physical_ids=[code+6*index for index,order in enumerate(orders) for code in order]
    routes=result['routes'];transitions=result['grasp_transitions']
    layout,_=fixture_layout(scene['arena']);p=scene['robot']['params']
    illegal=[]
    for index,row in enumerate(rows):
        pose=[float(row[k]) for k in ('x_m','y_m','yaw_rad')]
        if row['violations'] or not layout.check_robot_pose(*pose,length=p['length_m']+.002,width=p['width_m']+.002)['allowed']:
            illegal.append(index)
    max_jump=max((math.dist(a['blocks'][str(code)]['position'],b['blocks'][str(code)]['position'])
                  for a,b in zip(judge,judge[1:]) for code in material_codes
                  if b['time_s']-a['time_s']<=.0320001
                  if str(code) in a['blocks'] and str(code) in b['blocks']),default=math.inf)
    # Setup includes one explicit reset/settle outside episode.tick. It is
    # audited separately as the single trajectory reset, not a missing frame.
    active_frames=[row for row in judge if row['state']!='init']
    continuity=all(0<b['time_s']-a['time_s']<=.0320001 for a,b in zip(active_frames,active_frames[1:]))
    # reset() performs its own 17 rig ticks outside Episode.tick. If material
    # rotates during that documented setup gap, check its endpoints against
    # the actual carrier transform instead of imposing a 32ms jump bound.
    setup_gaps_ok=True;setup_gap_count=0
    for a,b in zip(judge,judge[1:]):
        if b['time_s']-a['time_s']<=.0320001:continue
        setup_gap_count+=1
        first_state = 'station_launch' if scene['handling'].get('station_lidar') else 'read_code_route'
        setup_gaps_ok=setup_gaps_ok and a['state']=='init' and b['state']==first_state and b['time_s']-a['time_s']<=.577
        if scene['handling'].get('raw_turntable'):
            origin=(*layout.raw_material_center,.045)
            ra,rb=a['turntable_orientation'],b['turntable_orientation']
            for code in a['blocks']:
                block_position=a['blocks'][code]['position'];q=b['blocks'][code]['position']
                local=[sum(ra[r*3+c]*(block_position[r]-origin[r]) for r in range(3)) for c in range(3)]
                predicted=[origin[r]+sum(rb[r*3+c]*local[c] for c in range(3)) for r in range(3)]
                setup_gaps_ok=setup_gaps_ok and math.dist(q,predicted)<1e-6
    grasp_codes=[e['code'] for e in events if e['state']=='grasp_confirmed']
    roughing=[e['score'] for e in events if e['state']=='roughing_confirmed']
    staging=[e['score'] for e in events if e['state']=='staging_confirmed']
    rates=[abs(float(rows[-1]['measured_'+name+'_rad_s'])) for name in ('fl','fr','rl','rr')]
    reset_jumps=sum(b["trial"]=="handling_start" and a["trial"]=="reset_settle" for a,b in zip(rows,rows[1:]))
    base_continuity=all(b["trial"]=="handling_start" or math.hypot(float(b["x_m"])-float(a["x_m"]),float(b["y_m"])-float(a["y_m"]))<=p["max_linear_m_s"]*(float(b["time_s"])-float(a["time_s"]))+.002 for a,b in zip(rows,rows[1:]))
    from .motion_profile import get_profile
    profile=scene["handling"].get("motion_profile",get_profile())
    speeds=profile["joints"]
    # Derived from declared joint/body rates, not a relaxed magic jump limit.
    block_step_bound=.032*(p["max_linear_m_s"]+p["max_yaw_rad_s"]*.42+
        speeds["reach"]+speeds["lift"]+.42*speeds["yaw"])+.002
    source_matches={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==value for name,value in meta['source_sha256'].items()}
    source_matches['controller']=hashlib.sha256((ROOT/'simulation/webots/controllers/mecanum_supervisor/mecanum_supervisor.py').read_bytes()).hexdigest()==meta['controller_sha256']
    q=rows[-1]
    final_pose=[float(q[k]) for k in ('x_m','y_m','yaw_rad')]
    inside=layout.check_robot_pose(*final_pose,length=p['length_m'],width=p['width_m'],start_zone_policy='require_contained')
    batch=result.get('transport')=='batch'
    departures=[event for event in events if event['state'] in ('batch_loaded','batch_recovered')]
    carrying_frames=[row for row in judge if row['state'] in ('roughing_route','staging_route')]
    # Independent truth positions must keep every intended block on the car,
    # not merely accept the controller's inventory flag at departure.
    carrying_ok=bool(carrying_frames) and all(
        math.hypot(frame['blocks'][str(code)]['position'][0]-frame['base_position'][0],
                   frame['blocks'][str(code)]['position'][1]-frame['base_position'][1])<.16
        and abs(frame['blocks'][str(code)]['position'][2]-.166)<.004
        for frame in carrying_frames for code in [c+6*(frame.get('batch',1)-1) for c in orders[frame.get('batch',1)-1]]) if batch else True
    world_bytes=(folder/'worlds/car_mecanum.wbt').read_bytes()
    payload_kind, payload_height, rings = archived_payload_profile(world_bytes.decode("utf-8"))
    max_payload_x=max_payload_y=0.
    min_separation=min_axis_gap=math.inf
    for frame in carrying_frames if batch else []:
        carried=[c+6*(frame.get('batch',1)-1) for c in orders[frame.get('batch',1)-1]]
        blocks=[frame['blocks'][str(code)] for code in carried]
        for index, block in enumerate(blocks):
            x, y = payload_extents(block, frame['base_position'], frame['base_orientation'], payload_height, rings)
            max_payload_x=max(max_payload_x,x)
            max_payload_y=max(max_payload_y,y)
            for other in blocks[index+1:]:
                separation, gap = payload_pair_gap(block, other, payload_height, rings)
                min_separation=min(min_separation,separation)
                min_axis_gap=min(min_axis_gap,gap)
    def placement_sequence(state,slot_key,centres):
        observed=[e for e in events if e['state']==state]
        targets=[(index+1,code,ring,centres[ring-1]) for index,order in enumerate(orders)
                 for code,ring in zip(order,task[slot_key][index])]
        if len(observed)!=len(targets):return False
        for event,(number,code,ring,xy) in zip(observed,targets):
            if (event.get('batch',1),event['code'],event.get('ring',ring))!=(number,code,ring):return False
            z=.03 if slot_key=='roughing_slots' else .03+.06*(number-1)
            if math.dist(event['score']['target_m'],(*xy,z))>1e-9:return False
            frames=[f for f in judge if abs(f['time_s']-event['time_s'])<1e-7]
            if len(frames)!=1:return False
            block=frames[0]['blocks'][str(code+6*(number-1))]
            if math.dist(block['position'],(*xy,z))>=.025:return False
        return True
    stack_events=[e for e in events if e['state']=='stack_confirmed']
    lower_events=[e for e in events if e['state']=='stack_lower_observed']
    stack_ok=lower_replay=True
    if batches==2:
        stack_ok=len(stack_events)==items and len(result['stack_scores'])==items
        for code,ring in zip(orders[1],task['staging_slots'][1]):
            lower=judge[-1]['blocks'].get(str(code));upper=judge[-1]['blocks'].get(str(code+6))
            if lower is None or upper is None:
                stack_ok=False
                continue
            a,b=lower['position'],upper['position'];xy=layout.staging_placements[ring-1]
            stack_ok=stack_ok and math.dist(a,(*xy,.03))<.025 and math.dist(b,(*xy,.09))<.025
            stack_ok=stack_ok and math.hypot(a[0]-b[0],a[1]-b[1])<.008 and abs(b[2]-a[2]-.06)<.003
            stack_ok=stack_ok and lower['orientation'][8]>.99 and upper['orientation'][8]>.99
            stack_ok=stack_ok and all(math.sqrt(sum(v*v for v in block['velocity'][:3]))<.015 for block in (lower,upper))
        lower_replay=len(lower_events)==items
        for event in lower_events:
            observation=event['observation']
            if scene["handling"].get("motion_profile", {}).get("locate_lower_cap"):
                lower_replay &= observation.get("expected_cap_radius_px") is not None and observation.get("plane_z_m") == .06
            lower_replay = lower_replay and replay_image(observation, event["code"])
    replenishments=[e for e in events if e['state']=='fixture_replenished']
    replenishment_ok=(not replenishments) if batches==1 else (
        len(replenishments)==1 and replenishments[0]['new_item_ids']==sorted(c+6 for c in orders[0])
        and all(str(c+6) not in f['blocks'] for f in judge if f['time_s']<replenishments[0]['time_s'] for c in orders[0])
        and all(str(c+6) in judge[-1]['blocks'] for c in orders[0]))
    bridge=result.get('bridge',{})
    bridge_ok=(bridge.get('accepted',0)>0 and bridge.get('dropped',0)==0 and
               bridge.get('stale',0)==0 and bridge.get('duplicate',0)==0 and bridge.get('crc_errors',0)==0)
    # Require the run to carry a coarse workspace sweep in addition to the
    # commanded-pose checks, so the mechanical-model boundary remains visible.
    arm_geometry=result.get('arm_geometry',{})
    arm_summary=arm_geometry.get('summary',{}) if isinstance(arm_geometry,dict) else {}
    arm_sweep=arm_summary.get('sweep',{}) if isinstance(arm_summary,dict) else {}
    arm_workspace_ok=(
        arm_sweep.get('sample_count',0)>=1000 and
        arm_sweep.get('unsafe_sample_count',-1)>=0 and
        0.0 <= arm_sweep.get('safe_sample_fraction',-1.0) <= 1.0 and
        arm_sweep.get('minimum_sampled_palm_bottom_m',float('inf')) != float('inf') and
        isinstance(arm_sweep.get('resolution'),dict) and
        all(int(arm_sweep['resolution'].get(axis,0))>=2 for axis in ('yaw','reach','lift'))
    )
    checks={
        'fresh_runner_success':meta['status']=='succeeded' and meta['result']['job_id']==meta['job_id'],
        'episode_complete':result['ok'] and events[-1]['state']=='complete' and result['failure'] is None,
        'camera_qr_matches_observed_order':bool(task) and expected==grasp_codes,
        'all_items_accounted':len(result['ledger'])==items*batches and set(result['ledger'].values())=={'staging'},
        'route_arrivals':len(routes)==(3*batches+2 if batch else 3*items+2) and all(route['arrived'] for route in routes),
        'batch_loaded_before_travel':not batch or (len(departures)==2*batches and all(event['codes']==orders[event.get('batch',1)-1] for event in departures) and carrying_ok),
        'payload_footprints_inside_chassis':not batch or (bool(carrying_frames) and max_payload_x<=p['length_m']/2+1e-6 and max_payload_y<=p['width_m']/2+1e-6),
        'payloads_separated':not batch or (bool(carrying_frames) and min_axis_gap >= (-1e-9 if rings else 0.)),
        'one_setup_reset':result['setup_resets']==1 and reset_jumps==1,
        'all_chassis_poses_legal':bool(rows) and not illegal and result['guard_hits']==0,
        'position_continuity':continuity and base_continuity and max_jump<block_step_bound and setup_gaps_ok and setup_gap_count<=1,
        'complete_grasp_cycles':all(sum(t['code']==code and t['action']==action for t in transitions)==count
            for code in physical_ids for action,count in (('attach',4),('release',4),('tray_retain',2))),
        'no_attachment_pose_jumps':len(transitions)==10*items*batches and all(t['world_pose_jump_m']<1e-6 and t.get('rotation_matrix_jump',math.inf)<1e-6 for t in transitions),
        'placements_scored':len(roughing)==len(staging)==items*batches and all(v['ok'] and v['error_m']<.025 and v['speed_m_s']<.015 for v in roughing+staging),
        'task_ring_mapping':placement_sequence('roughing_confirmed','roughing_slots',layout.roughing_placements) and placement_sequence('staging_confirmed','staging_slots',layout.staging_placements),
        'same_colour_stacks_stable_at_finish':stack_ok,
        'lower_layer_observations_replay':lower_replay,
        'explicit_new_material_replenishment':replenishment_ok,
        'pi_to_stm32_bridge_clean':bridge_ok,
        'arm_geometry_safe':bool(arm_geometry.get('checks')) and
            all(row.get('ok') is True for row in arm_geometry.get('checks',[])),
        'arm_workspace_sweep_recorded':arm_workspace_ok,
        'returned_and_stopped':inside['allowed'] and 'start_top' in inside['start_zone_contained_in'] and max(rates)<1e-9,
        'source_hashes_current':all(source_matches.values()),
        'world_hash_matches':hashlib.sha256(world_bytes).hexdigest()==meta['world_sha256'],
        "timing_recomputed_from_events":computed_timing==result["timing"],
        "referee_recomputed_and_passed":computed_referee==result["referee"] and computed_referee["passed"],
        "bridge_raw_frames_replay":replay["stats"]["accepted"]==result["bridge"]["accepted"] and all(v==0 for v in replay["last_command"]),
    }
    actuator_metrics=None
    if 'actuator_topology' in scene:
        from .actuator_topology import audit_capture
        actuator_metrics=audit_capture(folder/'actuator_commands.jsonl',scene['actuator_topology'])
        checks['lx01_actuator_routing_matches_pinout']=actuator_metrics['ok']
        checks['lx01_single_gripper_pb0_reserved']=actuator_metrics['pb0_commands']==0 and (folder/'worlds/car_mecanum.wbt').read_text(encoding='utf-8').count('name "arm_grip"')==1
    navigation_metrics=None
    if result.get("lidar_navigation",{}).get("enabled"):
        from .handling_navigation_audit import audit_navigation
        nav_checks,navigation_metrics=audit_navigation(folder,result,scene,judge)
        checks.update(nav_checks)
    settling=result.get("release_settling")
    if settling is not None:
        checks["released_items_visually_settled"]=len(settling)==4*items*batches and all(
            row["observation"]["time_s"]-row["released_s"]>=.256-1e-9 and
            row["observation"]["time_s"]-row["stable_since_s"]>=.128-1e-9 and
            replay_image(row["observation"],row["code"]) for row in settling)
    raw_metrics=None
    if scene['handling'].get('raw_turntable'):
        raw_checks,raw_metrics=audit_raw_windows(folder,judge,transitions,physical_ids,
                                                reuse_window=profile.get("reuse_raw_dwell",False))
        checks.update(raw_checks)
    return {'ok':all(checks.values()),'job_id':meta['job_id'],'checks':checks,'source_matches':source_matches,
            'items':items,'batches':batches,'order':grasp_codes,'routes':len(routes),'trajectory_rows':len(rows),
            'judge_frames':len(judge),'odometry_updates':result['odometry_updates'],'observed_reset_jumps':reset_jumps,
            'payload_geometry':payload_kind,'payload_transport_frames':len(carrying_frames),'min_payload_centerline_gap_m':min_axis_gap if math.isfinite(min_axis_gap) else None,
            'payload_max_body_xy_m':[max_payload_x,max_payload_y],'min_payload_center_separation_m':min_separation if math.isfinite(min_separation) else None,
            'max_block_frame_displacement_m':max_jump,'attachment_transitions':len(transitions),
            "declared_motion_step_bound_m":block_step_bound,"navigation_metrics":navigation_metrics,
            "task_elapsed_s":computed_timing["total_time_s"],"time_limit_s":limit,
            'max_attachment_position_jump_m':max(t['world_pose_jump_m'] for t in transitions),
            'max_attachment_rotation_matrix_jump':max(t.get('rotation_matrix_jump',math.inf) for t in transitions),
            'roughing_errors_m':[v['error_m'] for v in roughing],'staging_errors_m':[v['error_m'] for v in staging],
            'final_pose':final_pose,'final_wheel_rad_s':rates,'simulation_time_s':meta['result']['simulation_time_s'],
            'raw_window_metrics':raw_metrics,'arm_workspace_sweep':arm_sweep,
            'actuator_routing':actuator_metrics,'limitations':result['scope']}


if __name__=='__main__':
    report=audit(sys.argv[1]);print(json.dumps(report,ensure_ascii=False,indent=2));raise SystemExit(0 if report['ok'] else 1)
