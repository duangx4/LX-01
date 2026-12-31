"""Encoder-driven ideal mecanum rig, with explicit reset versus motion evidence."""
from __future__ import annotations
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

ROOT = Path(os.environ.get('WEBOTS_ARENA_PROJECT_ROOT', str(Path(__file__).resolve().parents[4])))
sys.path.insert(0, str(ROOT))
from controller import Supervisor
from simulation.webots.mecanum.core import forward, inverse, guarded_step, waypoint_command
from simulation.webots.mecanum.scene import fixture_layout
from simulation.webots.mecanum.planner import Planner
from simulation.webots.mecanum.perception import ScanMap, decode_scan
from simulation.webots.mecanum.coverage import Coverage
from simulation.webots.mecanum.odometry import Odometry
from simulation.webots.mecanum.race_conditions import GroundResponse, ground_wheel_deltas
from simulation.webots.mecanum.lidar_model import sensor_specs, simulated_scan, scan_options, coverage_options, due
from simulation.webots.arena.layout import build_layout
from simulation.webots.arena.model import canonical_json_bytes
from simulation.webots.mecanum.actuator_topology import ActuatorRouter, profile as actuator_profile

ORDER = ('fl','fr','rl','rr')
DT = .032

class Rig:
    def __init__(self, supervisor, scene, run_dir):
        self.s = supervisor
        self.scene = scene
        self.race_conditions = scene.get('race_conditions')
        self.ground = GroundResponse(self.race_conditions)
        self.p = scene['robot']['params']
        self.layout, _ = fixture_layout(scene['arena'])
        self.base = self.s.getFromDef('MECANUM_BASE')
        self.rotors = [self.s.getFromDef('ROTOR_'+name.upper()) for name in ORDER]
        self.attachment_checks = 0
        self.max_wheel_center_error_m = 0.
        self.max_axle_error = 0.
        self.attachment_failure = None
        self.position = self.base.getField('translation')
        self.rotation = self.base.getField('rotation')
        self.pose = tuple(scene['robot']['gui_start_pose'])
        self.actuators = ActuatorRouter(scene.get('actuator_topology', actuator_profile()),
                                       self.s.getTime, run_dir/'actuator_commands.jsonl')
        self.motors = [self.actuators.bind('wheel_'+name, self.s.getDevice('wheel_'+name)) for name in ORDER]
        self.sensors = [self.s.getDevice('encoder_'+name) for name in ORDER]
        for motor, sensor in zip(self.motors,self.sensors):
            motor.setPosition(float('inf'))
            motor.setVelocity(0)
            sensor.enable(32)
        self.cameras = [self.s.getDevice('arena_top_camera'),self.s.getDevice('arena_oblique_camera')]
        for camera in self.cameras: camera.enable(32)
        self.s.step(32)
        self.previous = [v.getValue() for v in self.sensors]
        self.rates = [0.]*4
        self.step_count = 0
        self.bounded = os.environ.get('MECANUM_MODE','keyboard') in ('suite', 'navigation', 'lidar_navigation', 'handling', 'handling_lidar_probe')
        self.blocked = []
        self.rows = []
        self.trial = 'initial'
        self.run_dir = run_dir
        self.last_command = (0.,0.,0.)
        self.turntable = self.s.getFromDef('TURNTABLE').getField('rotation')
        self.raw_motion=None
        settings=scene.get('handling',{}).get('raw_turntable')
        if settings:
            from simulation.webots.mecanum.raw_turntable import TurntableMotion
            self.raw_motion=TurntableMotion(**settings)
        self.lidar = self.s.getDevice('navigation_lidar')
        self.lidar_rear = self.s.getDevice('navigation_lidar_rear') if scene.get('navigation_lidar_rear') else None
        self.scan_sensors=[(self.s.getDevice(spec['name']),spec) for spec in sensor_specs(scene)]
        self.imu = self.s.getDevice('navigation_imu')
        self.imu.enable(32)
        self.scan_pose = self.pose
        self.last_scan_time = None

    def command(self, vx=0., vy=0., wz=0.):
        self.last_command = (vx,vy,wz)
        self.rates = inverse(vx,vy,wz,self.p)
        for motor, rate in zip(self.motors,self.rates): motor.setVelocity(rate)

    def tick(self):
        if getattr(self, 'interactive_poll', None): self.interactive_poll()
        budget=90000 if os.environ.get('MECANUM_MODE') in ('gui','handling','handling_lidar_probe') else 12000
        if self.bounded and self.step_count >= budget:
            raise RuntimeError('Bounded suite step budget exceeded')
        if self.raw_motion:
            self.turntable.setSFRotation([0.,0.,1.,self.raw_motion.angle(self.s.getTime()+DT)])
        if self.s.step(32) == -1: raise RuntimeError('World stopped during motion')
        # A normal simulation step applies the preceding Supervisor update.
        # Verify the rendered scene against that previous accepted pose.
        actual = self.base.getPosition()
        self.sampled_base_xy = tuple(actual[:2])
        self.scan_pose = self.pose  # Sensor frame precedes this tick's integration.
        if math.hypot(actual[0]-self.pose[0],actual[1]-self.pose[1]) > 1e-6:
            raise RuntimeError(f'Loaded scene pose {actual} differs from previous accepted pose {self.pose}')
        self.check_attachments()
        angles = [sensor.getValue() for sensor in self.sensors]
        increments = [a-b for a,b in zip(angles,self.previous)]
        self.previous = angles
        if not all(math.isfinite(v) for v in angles): raise RuntimeError('Non-finite encoders')
        ground_increments = ground_wheel_deltas(increments, self.race_conditions)
        delta = self.ground.advance(forward(ground_increments, self.p), self.pose[1], DT)
        candidate, violations = guarded_step(self.layout,self.pose,delta,self.p)
        if violations:
            self.blocked.append({'step':self.step_count,'trial':self.trial,'violations':violations})
            if not self.bounded and len(self.blocked)>1000: del self.blocked[:500]
            for motor in self.motors: motor.setVelocity(0)
        self.pose = candidate
        self.position.setSFVec3f([candidate[0],candidate[1],0.])
        self.rotation.setSFRotation([0.,0.,1.,candidate[2]])
        if not self.raw_motion:
            self.turntable.setSFRotation([0.,0.,1.,0. if self.scene.get('handling') else 2*math.pi*self.s.getTime()/8])
        # All three pose columns describe the same accepted post-integration pose.
        self.rows.append([self.step_count,self.s.getTime(),self.trial,*self.last_command,*self.rates,*[v/DT for v in increments],*candidate,';'.join(violations), self.imu.getRollPitchYaw()[2]])
        self.step_count += 1
        return violations

    def check_attachments(self):
        # Query rendered endpoint transforms relative to the moving chassis.
        # A joint anchor definition alone cannot detect a detached dynamic body.
        for name,rotor,sx,sy in zip(ORDER,self.rotors,(1,1,-1,-1),(1,-1,1,-1)):
            matrix = rotor.getPose(self.base)
            wanted = (sx*self.p['wheelbase_m']/2,sy*self.p['track_m']/2,self.p['wheel_radius_m'])
            error = math.sqrt(sum((matrix[i]-v)**2 for i,v in zip((3,7,11),wanted)))
            axle = math.sqrt(matrix[1]**2+(matrix[5]-1)**2+matrix[9]**2)
            self.max_wheel_center_error_m = max(self.max_wheel_center_error_m,error)
            self.max_axle_error = max(self.max_axle_error,axle)
            if not all(math.isfinite(v) for v in matrix) or error > 1e-6 or axle > 1e-6:
                self.attachment_failure = f'{name}: center_error={error}, axle_error={axle}'
                raise RuntimeError('Wheel attachment failed: '+self.attachment_failure)
            self.attachment_checks += 1

    def reset(self, pose, name):
        self.command()
        self.trial = 'reset_settle'
        for _ in range(16): self.tick()
        check = self.layout.check_robot_pose(*pose,length=self.p['length_m']+.002,width=self.p['width_m']+.002)
        if not check['allowed']: raise RuntimeError('Unsafe test reset: '+str(check))
        self.ground = GroundResponse(self.race_conditions)
        self.pose = tuple(pose)
        self.position.setSFVec3f([pose[0],pose[1],0.])
        self.rotation.setSFRotation([0.,0.,1.,pose[2]])
        self.base.resetPhysics()
        self.previous = [v.getValue() for v in self.sensors]
        self.blocked = []
        self.last_scan_time = None
        self.trial = name
        self.tick()

    def image(self, name):
        path = self.run_dir/'images'/name
        path.parent.mkdir(parents=True,exist_ok=True)
        if self.cameras[0].saveImage(str(path),100) != 0: raise RuntimeError('Cannot save image')
        return str(path)

    def geometry(self):
        bound = self.base.getField('boundingObject').getSFNode()
        box = bound.getField('children').getMFNode(0)
        actual = box.getField('size').getSFVec3f()
        expected = [self.p['length_m'],self.p['width_m'],self.p['height_m']]
        joints = []
        for name,sx,sy in [('fl',1,1),('fr',1,-1),('rl',-1,1),('rr',-1,-1)]:
            j = self.s.getFromDef('WHEEL_'+name.upper()).getField('jointParameters').getSFNode()
            anchor = j.getField('anchor').getSFVec3f()
            wanted = [sx*self.p['wheelbase_m']/2,sy*self.p['track_m']/2,self.p['wheel_radius_m']]
            axis = j.getField('axis').getSFVec3f()
            joints.append({'name':name,'anchor_m':anchor,'axis':axis,'ok':max(abs(a-b) for a,b in zip(anchor,wanted))<1e-6 and max(abs(a-b) for a,b in zip(axis,[0,1,0]))<1e-6})
        return {'envelope_m':actual,'wheel_joints':joints,'ok':max(abs(a-b) for a,b in zip(actual,expected))<1e-6 and all(j['ok'] for j in joints)}

def run_suite(rig):
    # Initial poses are explicit test resets, never credited as driven paths.
    trials = [
        ('forward',(-.35,0,0),(.125,0,0),128,(.162,0,0),None),
        ('backward',(.35,0,0),(-.125,0,0),128,(-.162,0,0),None),
        ('strafe_left',(0,-.35,0),(0,.125,0),128,(0,.162,0),None),
        ('strafe_right',(0,.35,0),(0,-.125,0),128,(0,-.162,0),None),
        ('turn_ccw',(0,0,0),(0,0,math.pi/2/(96*DT)),96,(0,0,math.pi/2),None),
        ('turn_cw',(0,0,0),(0,0,-math.pi/2/(96*DT)),96,(0,0,-math.pi/2),None),
        ('corridor_400mm',(0,-.8,math.pi/2),(.16,0,0),312,(0,.79744,math.pi/2),None),
        ('forbidden_guard',(-.85,.425,0),(.125,0,0),128,None,'forbidden:'),
        ('edge_guard',(.9,0,0),(.125,0,0),128,None,'outside_field'),
        ('obstacle_guard',(.85,.45,math.pi/2),(.125,0,0),128,None,'collision:obstacle_00'),
    ]
    results = []
    tolerances = rig.scene['robot']['acceptance']
    for name,start,cmd,steps,target,expected_guard in trials:
        rig.reset(start,name)
        image_start = rig.image(name+'_start.png')
        sample_start = len(rig.rows)
        for _ in range(steps): rig.command(*cmd); rig.tick()
        rig.command()
        for _ in range(32): rig.tick()
        final = rig.pose
        image_end = rig.image(name+'_end.png')
        measured = rig.rows[sample_start:]
        rates_observed = [max(abs(row[10+i]) for row in measured) for i in range(4)]
        pose_ok = rig.layout.check_robot_pose(*final,length=rig.p['length_m'],width=rig.p['width_m'])['allowed']
        if target is not None:
            error = math.hypot(final[0]-target[0],final[1]-target[1])
            yaw_error = abs(math.atan2(math.sin(final[2]-target[2]),math.cos(final[2]-target[2])))
            ok = error <= tolerances['position_tolerance_m'] and yaw_error <= tolerances['yaw_tolerance_rad'] and not rig.blocked and pose_ok
        else:
            error = yaw_error = None
            ok = bool(rig.blocked) and any(v.startswith(expected_guard) for b in rig.blocked for v in b['violations']) and pose_ok
        results.append({'name':name,'reset_pose':start,'command_body_m_s_rad_s':cmd,'target_pose':target,'actual_pose':final,'position_error_m':error,'yaw_error_rad':yaw_error,'max_measured_wheel_rad_s':rates_observed,'guard_hits':len(rig.blocked),'expected_guard':expected_guard,'final_pose_allowed':pose_ok,'ok':ok,'images':[image_start,image_end]})
    # Verify a zero command holds after the final wheel braking transient.
    rig.trial='stop_hold'
    before=rig.pose
    rig.command()
    for _ in range(64): rig.tick()
    drift=math.hypot(rig.pose[0]-before[0],rig.pose[1]-before[1])
    yaw_drift=abs(rig.pose[2]-before[2])
    results.append({'name':'stop_hold','position_drift_m':drift,'yaw_drift_rad':yaw_drift,'ok':drift<=tolerances['stop_drift_tolerance_m'] and yaw_drift<=tolerances['stop_yaw_tolerance_rad']})
    results.append(run_waypoints(rig))
    for name, start, goal in [
        ('planned_forbidden_detour', (-.85,.425,0.), (0.,.425,0.)),
        ('planned_obstacle_detour', (.85,.45,0.), (.85,1.04,0.)),
        ('planned_pose_goal', (0.,-.75,math.pi/2), (.75,0.,0.)),
    ]:
        results.append(run_navigation(rig, name, start, goal))
    results.append(run_planner_rejection(rig))
    results.append(run_scan_navigation(rig))
    results.append(run_scan_fault(rig, 'stale'))
    results.append(run_scan_fault(rig, 'invalid'))
    for motion,command in [('forward',(.08,0.,0.)),('reverse',(-.08,0.,0.)),
                           ('strafe',(0.,.08,0.)),('yaw',(0.,0.,.3))]:
        results.append(run_coverage_stop(rig,motion,command))
    results.append(run_odometry(rig))
    return results


def run_waypoints(rig):
    # One initial reset; every subsequent waypoint is reached by motor commands.
    start = (0., -.75, math.pi/2)
    targets = [(0., 0., math.pi/2), (0., 0., 0.), (.75, 0., 0.),
               (0., 0., 0.), (0., 0., -math.pi/2), (0., -.75, -math.pi/2)]
    rig.reset(start, 'continuous_waypoints')
    image_start = rig.image('continuous_waypoints_start.png')
    reached = []
    for index, target in enumerate(targets):
        rig.trial = f'continuous_waypoints_{index}'
        arrived = False
        for _ in range(1200):
            command, arrived = waypoint_command(rig.pose, target)
            rig.command(*command)
            if arrived:
                # Include braking before deciding whether the waypoint is reached.
                for _ in range(16): rig.tick()
                _, arrived = waypoint_command(rig.pose, target)
                if arrived: break
            else:
                rig.tick()
            if rig.blocked: break
        rig.command()
        reached.append({'target_pose': target, 'actual_pose': rig.pose,
                        'position_error_m': math.hypot(rig.pose[0]-target[0], rig.pose[1]-target[1]),
                        'yaw_error_rad': abs(math.atan2(math.sin(rig.pose[2]-target[2]), math.cos(rig.pose[2]-target[2]))),
                        'ok': arrived and not rig.blocked})
        if not reached[-1]['ok']: break
    return {'name': 'continuous_waypoints', 'reset_pose': start, 'setup_resets': 1,
            'waypoints': reached, 'guard_hits': len(rig.blocked),
            'ok': len(reached) == len(targets) and all(v['ok'] for v in reached),
            'images': [image_start, rig.image('continuous_waypoints_end.png')]}


def run_navigation(rig, name, start, goal):
    rig.reset(start, name)
    planner = Planner(rig.layout, rig.p)
    plan = planner.plan(rig.pose, goal)
    (rig.run_dir/(name+'_plan.json')).write_text(json.dumps(plan, indent=2)+'\n', encoding='utf-8')
    before = rig.image(name+'_start.png')
    checkpoints = []
    if plan['status'] == 'ok':
        path=plan['path'][1:]
        for index, target in enumerate(path):
            rig.trial = f'{name}_{index}'
            arrived = False
            for _ in range(1200):
                command, arrived = waypoint_command(rig.pose, target)
                rig.command(*command)
                if arrived:
                    if index==len(path)-1:
                        for _ in range(16): rig.tick()
                        _, arrived = waypoint_command(rig.pose, target)
                        if arrived: break
                    else:
                        break
                else:
                    rig.tick()
                if rig.blocked: break
            rig.command()
            checkpoints.append({'target_pose': target, 'actual_pose': rig.pose,
                                'ok': arrived and not rig.blocked})
            if not checkpoints[-1]['ok']: break
    # Stop and observe the final braking/hold state even on failure.
    rig.command()
    for _ in range(32): rig.tick()
    position_error = math.hypot(rig.pose[0]-goal[0], rig.pose[1]-goal[1])
    yaw_error = abs(math.atan2(math.sin(rig.pose[2]-goal[2]), math.cos(rig.pose[2]-goal[2])))
    return {'name': name, 'setup_resets': 1, 'plan': plan, 'waypoints': checkpoints,
            'actual_pose': rig.pose, 'position_error_m': position_error, 'yaw_error_rad': yaw_error,
            'guard_hits': len(rig.blocked),
            'ok': plan['status'] == 'ok' and len(checkpoints) == len(plan['path'])-1
                  and all(v['ok'] for v in checkpoints) and not rig.blocked
                  and position_error <= .005 and yaw_error <= .01,
            'images': [before, rig.image(name+'_end.png')]}


def run_planner_rejection(rig):
    rig.reset((0.,0.,0.), 'planner_rejection')
    start = rig.pose
    invalid = Planner(rig.layout, rig.p).plan(start, (.85,.85,0.))
    limited = Planner(rig.layout, rig.p).plan(start, (.75,0.,0.), max_expansions=1)
    rig.command()
    for _ in range(64): rig.tick()
    drift = math.hypot(rig.pose[0]-start[0], rig.pose[1]-start[1])
    yaw_drift = abs(rig.pose[2]-start[2])
    rates = [abs(rig.rows[-1][10+i]) for i in range(4)]
    return {'name': 'planner_rejection', 'invalid_goal': invalid, 'search_limit': limited,
            'position_drift_m': drift, 'yaw_drift_rad': yaw_drift, 'final_wheel_rad_s': rates,
            'ok': invalid['status'] == 'invalid_goal' and limited['status'] == 'budget_exhausted'
                  and not invalid['path'] and not limited['path']
                  and drift <= 1e-9 and yaw_drift <= 1e-9 and max(rates) <= 1e-9}


def read_scan(rig, memory):
    timestamp = rig.s.getTime()
    spec=rig.scene['navigation_lidar']
    if not due(timestamp,rig.last_scan_time,spec):
        return memory.fault is None
    scans=[]
    try:
        ok=True
        for index,(sensor,spec) in enumerate(rig.scan_sensors):
            raw,ranges=simulated_scan(sensor,spec)
            points=decode_scan(raw,ranges,**scan_options(spec))
            offset=tuple(spec['translation_m'][:2])
            yaw=spec.get('yaw_rad',0.);fov=spec.get('field_of_view_rad',2*math.pi)
            ok=memory.ingest(points,rig.scan_pose,timestamp,rig.p,offset=offset,
                             allow_same_timestamp=index>0,sensor_yaw=yaw) and ok
            if getattr(rig,'coverage',None) is not None:
                ok=rig.coverage.observe(ranges,rig.scan_pose,timestamp,offset=offset,
                    allow_same_timestamp=index>0,sensor_yaw=yaw,field_of_view=fov,
                    **coverage_options(spec)) and ok
                if not ok:memory.fault='coverage_scan_invalid'
            scans.append({'name':spec['name'],'ranges':[v if math.isfinite(v) else 'inf' for v in ranges],
                          'points':[list(v) if all(math.isfinite(x) for x in v) else None for v in points]})
    except ValueError as exc:
        memory.fault=str(exc);ok=False
    with (rig.run_dir/'lidar_observations.jsonl').open('a',encoding='utf-8') as stream:
        stream.write(json.dumps({'trial':rig.trial,'time_s':timestamp,'pose':rig.scan_pose,
            'ok':ok,'fault':memory.fault,'cells':list(memory.cells.values()),'scans':scans,
            'ranges':scans[0]['ranges'] if scans else [],
            'rear_ranges':scans[1]['ranges'] if len(scans)>1 else [],
            'points':scans[0]['points'] if scans else []})+'\n')
    if ok:rig.last_scan_time=timestamp
    return ok


def enable_scan(rig):
    rig.last_scan_time=None
    for sensor,spec in rig.scan_sensors:
        # Render at the control tick; ingest only at the profile cadence so
        # every recorded snapshot has its matching encoder/IMU pose.
        sensor.enable(32);sensor.enablePointCloud()
    rig.command()
    rig.tick()


def run_scan_navigation(rig, *, start=(.85,0.,math.pi/2), goal=(.85,1.04,math.pi/2), name='lidar_unknown_obstacle', require_detection=True, require_coverage=False):
    rig.reset(start,name)
    enable_scan(rig)
    # Field bounds are rule geometry, not fixture/obstacle truth.  Supplying
    # them lets perception discard returns from the outside face of the arena
    # wall while retaining unknown objects inside the legal field.
    known = build_layout(rig.scene['arena'],seed=42,obstacle_count=0)
    memory = ScanMap(field_half=known.half)
    lidar_translation=rig.scene.get('navigation_lidar',{}).get('translation_m',[.155,0.,.09])
    rig.coverage=Coverage(offset=tuple(lidar_translation[:2])) if require_coverage else None
    coverage_stop=None
    # Build only rule geometry. Do NOT use fixture_layout's obstacle coordinates.
    known.obstacles = ()
    plan = Planner(known,rig.p).plan(rig.pose,goal)
    plans = [plan]
    target_index = 1
    first_detection = None
    status = 'running'
    before = rig.image(name+'_start.png')
    for iteration in range(3200):
        scan_spec=rig.scene['navigation_lidar']
        sample_due=(due(rig.s.getTime(),rig.last_scan_time,scan_spec)
                    if scan_spec.get('model')=='stl19p' else iteration%4==0)
        if sample_due:
            if not read_scan(rig,memory): status='sensor_fault'; break
            known.obstacles = memory.obstacles()
            # Planning reserves 10mm; the tracker may stop 5mm short of a
            # waypoint. Spend that explicit error budget when checking the
            # path from the actual pose, retaining 5mm physical clearance.
            checker = Planner(known,rig.p,clearance=.005)
            remaining = [rig.pose]+plan['path'][target_index:]
            if any(not checker.edge_allowed(a,b) for a,b in zip(remaining,remaining[1:])):
                if first_detection is None:
                    first_detection = {'pose':rig.pose,'time_s':rig.s.getTime(),
                        'distance_from_start_m':math.hypot(rig.pose[0]-start[0],rig.pose[1]-start[1])}
                rig.command()
                for _ in range(16): rig.tick()
                if not read_scan(rig,memory): status='sensor_fault'; break
                known.obstacles = memory.obstacles()
                plan = Planner(known,rig.p).plan(rig.pose,goal)
                plans.append(plan)
                target_index = 1
        if not memory.healthy(rig.s.getTime()): status='stale_scan'; break
        if plan['status']!='ok': status='planning_failed'; break
        if target_index >= len(plan['path']): status='arrived'; break
        command,arrived = waypoint_command(rig.pose,plan['path'][target_index])
        if require_coverage:
            decision=rig.coverage.permits(rig.pose,command,rig.s.getTime(),rig.p)
            if not decision['allowed']:
                coverage_stop=decision
                status='coverage_stop'
                break
        rig.command(*command)
        if arrived:
            for braking_step in range(8):
                rig.tick()
                if (scan_spec.get('model')=='stl19p' or braking_step%4==3) and not read_scan(rig,memory):
                    status='sensor_fault'
                    break
            if status=='sensor_fault': break
            _,arrived = waypoint_command(rig.pose,plan['path'][target_index])
            if arrived: target_index += 1
        else: rig.tick()
        if rig.blocked: status='truth_guard'; break
    else:
        status='execution_timeout'
    rig.command()
    for _ in range(32): rig.tick()
    rig.lidar.disable()
    error = math.hypot(rig.pose[0]-goal[0],rig.pose[1]-goal[1])
    yaw_error = abs(math.atan2(math.sin(rig.pose[2]-goal[2]),math.cos(rig.pose[2]-goal[2])))
    result = {'name':name,'status':status,'setup_resets':1,'initial_obstacles':0,
        'map_source':'onboard lidar XYZ returns + encoder odometry; rule geometry only',
        'first_detection':first_detection,'scan_frames':memory.frames,'observation_cells':list(memory.cells.values()),
        'observed_obstacles':[{'x':v.x,'y':v.y,'radius_m':v.radius_m} for v in memory.obstacles()],
        'replans':len(plans)-1,'plans':plans,'actual_pose':rig.pose,'position_error_m':error,'yaw_error_rad':yaw_error,
        'guard_hits':len(rig.blocked),'images':[before,rig.image(name+'_end.png')],
        'require_coverage':require_coverage,'coverage_stop':coverage_stop,
        'ok':status=='arrived' and error<=.005 and yaw_error<=.01 and not rig.blocked
             and (not require_detection or len(plans)>1 and first_detection is not None and first_detection['distance_from_start_m']>.01)}
    (rig.run_dir/(name+'_plans.json')).write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    rig.coverage=None
    return result


def run_handling_lidar_probe(rig, *, name='handling_lidar_probe'):
    """Probe handling-world lidar coverage without changing handling navigation.

    This deliberately stops at the safety gate: it samples configured scans
    from the handling start pose and asks Coverage whether a short forward
    sweep is authorized. All commands remain zero throughout the probe.
    """
    rig.reset((1.04,1.04,0.), name)
    enable_scan(rig)
    front_offset=tuple(rig.scene.get('navigation_lidar',{}).get('translation_m',[.155,0.,.09])[:2])
    memory=ScanMap(field_half=rig.layout.half)
    rig.coverage=Coverage(offset=front_offset)
    scan_results=[]
    for _ in range(8):
        ok=read_scan(rig,memory)
        scan_results.append({'time_s':rig.s.getTime(),'ok':ok,'fault':memory.fault,
                             'frames':memory.frames,'coverage_frames':rig.coverage.frames})
        if not ok: break
        rig.command()
        rig.tick()
    command=(.08,0.,0.)
    decision=rig.coverage.permits(rig.pose,command,rig.s.getTime(),rig.p)
    before=rig.pose
    rig.command()
    for _ in range(16): rig.tick()
    after=rig.pose
    rig.lidar.disable()
    if rig.lidar_rear is not None:rig.lidar_rear.disable()
    rig.coverage=None
    displacement=math.hypot(after[0]-before[0],after[1]-before[1])
    status='sweep_observed' if decision['allowed'] else 'coverage_stop'
    result={'name':name,'status':status,'setup_resets':1,
            'map_source':'handling-world onboard lidar probe; no arm navigation switch',
            'scan_results':scan_results,'scan_frames':memory.frames,
            'coverage_frames':scan_results[-1]['coverage_frames'] if scan_results else 0,
            'sensor_count':len(sensor_specs(rig.scene)),
            'sensor_model':rig.scene['navigation_lidar'].get('model','generic'),
            'requested_command':command,'coverage_decision':decision,'pose_before_gate':before,'pose_after_gate':after,
            'displacement_after_gate_m':displacement,'yaw_drift_after_gate_rad':abs(after[2]-before[2]),'guard_hits':len(rig.blocked),
            'ok':bool(scan_results) and all(row['ok'] for row in scan_results)
                 and decision['reason'] in ('unobserved_sweep','observed_sweep')
                 and not rig.blocked and displacement<=1e-9 and abs(after[2]-before[2])<=1e-9,
            'scope':'stationary observation and safety-gate experiment only; uses supervisor pose; default handling remains known-map navigation'}
    (rig.run_dir/(name+'_result.json')).write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    return result


def run_coverage_stop(rig, motion, command):
    rig.reset((0.,0.,0.),'coverage_'+motion+'_stop')
    lidar_translation=rig.scene.get('navigation_lidar',{}).get('translation_m',[.155,0.,.09])
    rig.coverage=Coverage(offset=tuple(lidar_translation[:2]))
    memory=ScanMap(field_half=rig.layout.half)
    enable_scan(rig)
    before=rig.pose
    decisions=[]
    for _ in range(32):
        if not read_scan(rig,memory): raise RuntimeError('Coverage trial scan invalid')
        decision=rig.coverage.permits(rig.pose,command,rig.s.getTime(),rig.p)
        decisions.append(decision)
        rig.command(*(command if decision['allowed'] else (0.,0.,0.)))
        rig.tick()
    rig.command()
    for _ in range(16): rig.tick()
    drift=math.hypot(rig.pose[0]-before[0],rig.pose[1]-before[1])
    yaw_drift=abs(rig.pose[2]-before[2])
    rates=[abs(rig.rows[-1][10+i]) for i in range(4)]
    result={'name':'coverage_'+motion+'_stop','requested_command':command,
        'decision':decisions[0],'rejected_commands':sum(not v['allowed'] for v in decisions),
        'scan_frames':rig.coverage.frames,'observed_free_cells':len(rig.coverage.free),
        'position_drift_m':drift,'yaw_drift_rad':yaw_drift,'final_wheel_rad_s':rates,
        'guard_hits':len(rig.blocked),'ok':all(not v['allowed'] for v in decisions)
        and drift<1e-9 and yaw_drift<1e-9 and max(rates)<1e-9 and not rig.blocked}
    rig.lidar.disable()
    rig.coverage=None
    return result


def run_odometry(rig):
    rig.reset((0.,0.,0.),'encoder_imu_odometry')
    estimator=Odometry(rig.p,(0.,0.,0.),[v.getValue() for v in rig.sensors],rig.s.getTime())
    initial={'pose':estimator.pose,'angles':list(estimator.angles),'time_s':estimator.time}
    rows=[]
    max_position_error=max_yaw_error=0.
    commands=[(.04,0.,0.),(0.,0.,.2),(0.,.02,0.),(-.03,0.,0.),(0.,0.,-.15),(0.,0.,0.)]
    for command in commands:
        for _ in range(32):
            rig.command(*command)
            rig.tick()
            angles=[v.getValue() for v in rig.sensors]
            imu_yaw=rig.imu.getRollPitchYaw()[2]
            ok=estimator.update(angles,imu_yaw,rig.s.getTime())
            error=math.hypot(estimator.pose[0]-rig.pose[0],estimator.pose[1]-rig.pose[1])
            yaw_error=abs(math.atan2(math.sin(estimator.pose[2]-rig.pose[2]),math.cos(estimator.pose[2]-rig.pose[2])))
            max_position_error=max(max_position_error,error)
            max_yaw_error=max(max_yaw_error,yaw_error)
            rows.append({'time_s':rig.s.getTime(),'encoder_angles_rad':angles,'imu_yaw_rad':imu_yaw,
                'estimate':estimator.pose,'truth_for_scoring':rig.pose,'ok':ok,'fault':estimator.fault})
    rig.command()
    (rig.run_dir/'independent_odometry.json').write_text(json.dumps({'initial':initial,'samples':rows},indent=2)+'\n',encoding='utf-8')
    return {'name':'encoder_imu_odometry','updates':estimator.updates,'max_position_error_m':max_position_error,
            'max_yaw_error_rad':max_yaw_error,'max_heading_residual_rad':estimator.max_heading_residual,
            'guard_hits':len(rig.blocked),'ok':all(r['ok'] for r in rows) and estimator.updates==192
            and max_position_error<.001 and max_yaw_error<.001 and not rig.blocked,
            'scope':'independent estimator shadow run only; navigation not switched; ideal sensors, no slip'}


def run_scan_fault(rig, kind):
    rig.reset((0.,0.,0.),'lidar_'+kind+'_stop')
    enable_scan(rig)
    memory = ScanMap()
    read_scan(rig,memory)
    for _ in range(20):
        rig.command(.08,0,0)
        rig.tick()
        read_scan(rig,memory)
    pre_fault_healthy = memory.healthy(rig.s.getTime())
    fault_pose = rig.pose
    if kind=='invalid': memory.ingest([(math.nan,0.,0.)],rig.scan_pose,rig.s.getTime()+.001,rig.p)
    stop_step = None
    for step in range(64):
        healthy = memory.healthy(rig.s.getTime())
        rig.command(.08 if healthy else 0.,0,0)
        if not healthy and stop_step is None: stop_step = step
        rig.tick()
    final_rates = [abs(rig.rows[-1][10+i]) for i in range(4)]
    drift = math.hypot(rig.pose[0]-fault_pose[0],rig.pose[1]-fault_pose[1])
    rig.lidar.disable()
    return {'name':'lidar_'+kind+'_stop','fault':memory.fault or 'stale_scan', 'pre_fault_healthy':pre_fault_healthy,
        'stop_after_steps':stop_step,'displacement_after_fault_m':drift,'final_wheel_rad_s':final_rates,
        'guard_hits':len(rig.blocked),'ok':pre_fault_healthy and stop_step is not None and stop_step<=8 and
        drift<=.025 and max(final_rates)<=1e-9 and not rig.blocked}

def main():
    s=Supervisor()
    mode=os.environ.get('MECANUM_MODE','keyboard')
    scene_path=Path(os.environ.get('MECANUM_SCENE',str(ROOT/'simulation/webots/mecanum/scene.json')))
    scene=json.loads(scene_path.read_text(encoding='utf-8'))
    run_dir=Path(os.environ.get('MECANUM_RUN_DIR',str(ROOT/'logs/webots-mecanum'/('manual-'+time.strftime('%Y%m%d-%H%M%S')))))
    run_dir.mkdir(parents=True,exist_ok=True)
    result={'schema':'car_mecanum_result/v1','job_id':os.environ.get('MECANUM_JOB_ID'),'status':'failed','model':scene['model'],'scene_sha256':hashlib.sha256(canonical_json_bytes(scene)).hexdigest(),'world_sha256':os.environ.get('MECANUM_WORLD_SHA256'),'started_unix':time.time(),'reset_note':'Trial setup resets are excluded from motion paths','trials':[]}
    rig=None
    interactive=False
    try:
        rig=Rig(s,scene,run_dir)
        result['geometry']=rig.geometry()
        if mode == 'gui':
            from simulation.webots.mecanum.interactive import Session
            interactive=True
            Session(s,scene,run_dir,Rig,rig).run()
            return
        if mode in ('suite', 'navigation', 'lidar_navigation', 'handling', 'handling_lidar_probe'):
            if mode == 'handling':
                from simulation.webots.mecanum.handling import run_handling
                fault=json.loads(os.environ.get('MECANUM_BRIDGE_FAULT','{}'))
                limit=os.environ.get('MECANUM_REFEREE_TIME_LIMIT')
                limit=float(limit) if limit else None
                result['trials']=[run_handling(rig,int(os.environ.get('MECANUM_ITEMS','1')),bridge_fault=fault,referee_time_limit_s=limit)]
            elif mode == 'handling_lidar_probe':
                result['trials']=[run_handling_lidar_probe(rig)]
            elif mode == 'suite':
                result['trials']=run_suite(rig)
            elif mode == 'lidar_navigation':
                result['trials']=[run_scan_navigation(rig, name='lidar_route',require_detection=False,
                    require_coverage=os.environ.get('MECANUM_REQUIRE_COVERAGE')=='1',
                    start=json.loads(os.environ['MECANUM_START']), goal=json.loads(os.environ['MECANUM_GOAL']))]
            else:
                result['trials']=[run_navigation(rig, 'planned_route',
                    json.loads(os.environ['MECANUM_START']), json.loads(os.environ['MECANUM_GOAL']))]
            result['status']='ok' if result['geometry']['ok'] and all(t['ok'] for t in result['trials']) else 'failed'
        else:
            keyboard=s.getKeyboard(); keyboard.enable(32)
            print('IDEAL MECANUM: W/S forward/back, A/D strafe, Q/E yaw; SPACE stop. Focus 3D view. No real hardware.')
            expiry=0.0
            active=(0.,0.,0.)
            input_count=0
            status_step=0
            while True:
                # A short key pulse remains visible for at most 160ms.
                keys=[]
                key=keyboard.getKey()
                raw_keys=[]
                while key!=-1:
                    raw_keys.append(key)
                    keys.append(key & keyboard.KEY)
                    key=keyboard.getKey()
                if raw_keys: print(f'RAW_KEYS {raw_keys}',flush=True)
                mapping={ord('W'):(.12,0,0),ord('S'):(-.12,0,0),ord('A'):(0,.12,0),ord('D'):(0,-.12,0),ord('Q'):(0,0,.5),ord('E'):(0,0,-.5)}
                message=s.wwiReceiveText()
                while message is not None:
                    if message in ('W','S','A','D','Q','E','STOP'):
                        active=mapping.get(ord(message) if len(message)==1 else 32,(0.,0.,0.))
                        expiry=s.getTime()+.5 if message!='STOP' else 0
                        input_count+=1
                        print(f'PANEL {message} command={active} pose={rig.pose}',flush=True)
                        with (run_dir/'interactive_events.jsonl').open('a',encoding='utf-8') as event_log:
                            event_log.write(json.dumps({'source':'panel','key':message,'time':s.getTime(),'pose_before':rig.pose})+'\n')
                    message=s.wwiReceiveText()
                for key in keys:
                    if key in mapping:
                        active=mapping[key]; expiry=s.getTime()+.16; input_count+=1
                        print(f'KEY {chr(key)} command={active} pose={rig.pose}',flush=True)
                if 32 in keys: active=(0.,0.,0.); expiry=0; input_count+=1
                cmd=active if s.getTime()<expiry else (0.,0.,0.)
                rig.command(*cmd); rig.tick()
                status_step+=1
                if status_step%8==0 or keys:
                    status={'sim_time_s':s.getTime(),'pose':rig.pose,'command':cmd,'wheel_target_rad_s':rig.rates,'input_count':input_count,'guard_hits':len(rig.blocked),'geometry_ok':result['geometry']['ok'],'wheel_center_max_error_m':rig.max_wheel_center_error_m,'wheel_attachment_checks':rig.attachment_checks}
                    (run_dir/'interactive_status.json').write_text(json.dumps(status,indent=2),encoding='utf-8')
                    s.wwiSendText(json.dumps(status))
                # Bound in-memory telemetry in an interactive session.
                if len(rig.rows)>1000: del rig.rows[:500]
    except Exception:
        result['error']=traceback.format_exc()
        print(result['error'],file=sys.stderr)
        if mode not in ('suite', 'navigation', 'lidar_navigation', 'handling', 'handling_lidar_probe'): s.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
    finally:
        if rig is not None:
            rig.command()
            result['actuator_routing'] = rig.actuators.snapshot()
            rig.actuators.close()
            result['steps']=rig.step_count
            result['wheel_attachments']={'checks':rig.attachment_checks,'max_center_error_m':rig.max_wheel_center_error_m,'max_axle_error':rig.max_axle_error,'failure':rig.attachment_failure,'ok':rig.attachment_failure is None and rig.attachment_checks==4*rig.step_count and rig.step_count>0}
            result['simulation_time_s']=s.getTime()
            with (run_dir/'trajectory.csv').open('w',encoding='utf-8',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(['step','time_s','trial','cmd_vx','cmd_vy','cmd_wz',*[f'cmd_{n}_rad_s' for n in ORDER],*[f'measured_{n}_rad_s' for n in ORDER],'x_m','y_m','yaw_rad','violations','imu_yaw_rad'])
                writer.writerows(rig.rows)
        result['finished_unix']=time.time()
        result_path=run_dir/'result.json'
        if not interactive or not result_path.exists():
            result_path.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        if mode in ('suite', 'navigation', 'lidar_navigation', 'handling', 'handling_lidar_probe'): s.simulationQuit(0 if result['status']=='ok' else 1)

if __name__=='__main__': main()
