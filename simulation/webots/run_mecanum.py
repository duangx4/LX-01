"""Generate or run the isolated ideal-mecanum acceptance scene."""
from __future__ import annotations
import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from simulation.webots.mecanum.race_conditions import EFFECTS
from simulation.webots.mecanum.scene import generate
from simulation.webots.mecanum.station_policy import SKIPPED_STOPS
from simulation.webots.arena.runner import ArenaRuntime

def run(timeout=120, *, start=None, goal=None, lidar=False, require_coverage=False, handling=False, handling_lidar_probe=False, items=1, task_code='123+321',batches=1,raw_turntable=None,bridge_fault=None,referee_time_limit_s=None,task_seed=None,lidar_mount='front_low',gui=False,motion_profile="baseline",handling_lidar=False,lidar_model="generic",lidar_position=None, race_seed=None, race_effects=None, station_lidar=False, station_policy="all"):
    if gui:
        if handling_lidar_probe or start is not None or lidar or require_coverage or bridge_fault:
            raise ValueError('gui cannot combine with bounded navigation/probe/fault modes')
        handling=True
    if race_seed is not None and not handling:
        raise ValueError("race seed requires handling mode")
    if race_effects is not None and (race_seed is None or race_effects not in EFFECTS):
        raise ValueError("race effects require a race seed and a valid effect")
    if station_policy not in SKIPPED_STOPS or (station_policy != "all" and not station_lidar):
        raise ValueError("station policy requires station lidar and a valid choice")
    if station_lidar and (not handling or handling_lidar or lidar_model != 'stl19p' or lidar_position is not None or lidar_mount != 'front_low'):
        raise ValueError("station lidar requires handling with a single pivot-mounted STL-19P")
    if handling_lidar:
        if not handling:raise ValueError("handling_lidar requires handling mode")
        if lidar_mount=="front_low" and lidar_model=="generic":lidar_mount="corner_low"
    if batches not in (1,2) or (batches==2 and (not handling or items!=3)):
        raise ValueError('two batches require handling and all three items')
    if handling and handling_lidar_probe: raise ValueError('handling cannot combine with handling_lidar_probe')
    if handling_lidar_probe and (start is not None or lidar or require_coverage): raise ValueError('handling_lidar_probe cannot combine with navigation modes')
    if handling_lidar_probe and (items!=1 or raw_turntable is not None or bridge_fault is not None or referee_time_limit_s is not None or task_seed is not None):
        raise ValueError('handling_lidar_probe cannot combine with handling task options')
    if handling and (start is not None or lidar or require_coverage): raise ValueError('handling cannot combine with navigation modes')
    if items not in (1,2,3): raise ValueError('items must be 1..3')
    if (start is None) != (goal is None): raise ValueError('start and goal must be supplied together')
    if lidar and start is None: raise ValueError('lidar requires start and goal')
    if require_coverage and not lidar: raise ValueError('require_coverage needs lidar')
    if task_seed is not None:
        from simulation.webots.mecanum.task_plan import random_competition_task
        if not isinstance(task_seed,int) or isinstance(task_seed,bool): raise ValueError('task seed must be an integer')
        task_code=random_competition_task(task_seed)
    if referee_time_limit_s is not None and (not math.isfinite(referee_time_limit_s) or referee_time_limit_s<=0):
        raise ValueError('referee time limit must be positive')
    if start is not None and (len(start)!=3 or len(goal)!=3 or not all(math.isfinite(v) for v in (*start,*goal))):
        raise ValueError('Expected finite start and goal SE(2) poses')
    if not math.isfinite(timeout) or not 1 <= timeout <= 600: raise ValueError('timeout must be 1..600 seconds')
    runtime=ArenaRuntime.discover(ROOT)
    job=datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
    folder=ROOT/'logs/webots-mecanum'/job
    paths,scene_hash,world_hash=generate(folder,handling=handling or handling_lidar_probe,task_code=task_code,batches=batches,raw_turntable=raw_turntable,lidar_mount=lidar_mount,motion_profile=motion_profile,handling_lidar=handling_lidar,lidar_model=lidar_model,lidar_position=lidar_position,
                                         race_seed=race_seed, race_effects=race_effects or "both", station_lidar=station_lidar, station_policy=station_policy)
    controller=folder/'controllers/mecanum_supervisor/mecanum_supervisor.py'
    controller.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(ROOT/'simulation/webots/controllers/mecanum_supervisor/mecanum_supervisor.py',controller)
    env=runtime.environment(folder,job,config_sha256=scene_hash,config_file_sha256=scene_hash,world_sha256=world_hash,semantic_map_sha256=hashlib.sha256(paths['map'].read_bytes()).hexdigest(),map_path=paths['map'],world_path=paths['world'])
    env.update(MECANUM_MODE='suite',MECANUM_RUN_DIR=str(folder),MECANUM_SCENE=str(paths['scene']),MECANUM_WORLD_SHA256=world_hash,MECANUM_JOB_ID=job)
    env['MECANUM_REQUIRE_COVERAGE']='1' if require_coverage else '0'
    if handling: env.update(MECANUM_MODE='handling',MECANUM_ITEMS=str(items))
    if handling_lidar_probe: env.update(MECANUM_MODE='handling_lidar_probe')
    if gui: env['MECANUM_MODE']='gui'
    if handling: env['MECANUM_BRIDGE_FAULT']=json.dumps(bridge_fault or {})
    if handling and referee_time_limit_s is not None: env['MECANUM_REFEREE_TIME_LIMIT']=str(float(referee_time_limit_s))
    if start is not None:
        env.update(MECANUM_MODE='lidar_navigation' if lidar else 'navigation', MECANUM_START=json.dumps(start), MECANUM_GOAL=json.dumps(goal))
    env.pop('WEBOTS_SAFE_MODE',None)
    port=os.environ.get('MECANUM_PORT','18351')
    command=[str(runtime.webots_exe),'--port='+port,'--batch','--mode=fast','--no-rendering','--minimize','--stdout','--stderr',str(paths['world'])]
    meta={'job_id':job,'run_dir':str(folder),'model':'ideal encoder-driven kinematics, not contact dynamics','status':'failed','world_sha256':world_hash,'scene_sha256':scene_hash,'controller_sha256':hashlib.sha256(controller.read_bytes()).hexdigest()}
    meta['source_sha256']={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (
        'simulation/webots/mecanum/core.py', 'simulation/webots/mecanum/planner.py',
        'simulation/webots/mecanum/scene.py', 'simulation/webots/arena/layout.py')}
    meta['source_sha256']['simulation/webots/mecanum/perception.py']=hashlib.sha256((ROOT/'simulation/webots/mecanum/perception.py').read_bytes()).hexdigest()
    meta['source_sha256']['simulation/webots/mecanum/coverage.py']=hashlib.sha256((ROOT/'simulation/webots/mecanum/coverage.py').read_bytes()).hexdigest()
    meta['source_sha256']['simulation/webots/mecanum/odometry.py']=hashlib.sha256((ROOT/'simulation/webots/mecanum/odometry.py').read_bytes()).hexdigest()
    if handling or handling_lidar_probe:
        import cv2
        import numpy
        import PIL
        from importlib.metadata import version
        material_source = 'simulation/webots/arena/material.py'
        meta['source_sha256'][material_source] = hashlib.sha256((ROOT/material_source).read_bytes()).hexdigest()
        meta['dependencies']={'opencv-python-headless':cv2.__version__,'numpy':numpy.__version__,
                              'pillow':PIL.__version__,'qrcode':version('qrcode')}
        for name in ('handling.py','vision.py','manipulation_scene.py','grasp_adapter.py','task_plan.py','raw_window.py','raw_turntable.py','bridge.py','bridge_replay.py','recovery.py','timing.py','referee.py','arm_geometry.py','motion_profile.py','handling_navigation.py','wrist_camera.py','floor_localization.py','garage_corner.py'):
            key='simulation/webots/mecanum/'+name
            meta['source_sha256'][key]=hashlib.sha256((ROOT/key).read_bytes()).hexdigest()
        meta['request']={'handling':handling,'handling_lidar_probe':handling_lidar_probe,'items':items,'batches':batches,'task_code_fixture':task_code,'task_seed':task_seed,'raw_turntable':raw_turntable,'bridge_fault':bridge_fault,'referee_time_limit_s':referee_time_limit_s,'lidar_mount':lidar_mount,'motion_profile':motion_profile,'handling_lidar':handling_lidar,'lidar_model':lidar_model,'lidar_position':lidar_position}
    if station_lidar:
        meta["request"].update(station_lidar=True, station_policy=station_policy)
        for name in ("station_lidar.py", "axis_odometry.py", "station_lidar_match.py", "station_policy.py", "lidar_mount.py"):
            source = "simulation/webots/mecanum/" + name
            meta["source_sha256"][source] = hashlib.sha256((ROOT/source).read_bytes()).hexdigest()
    if race_seed is not None:
        race_scene = json.loads(paths['scene'].read_text(encoding='utf-8'))
        meta['race_conditions'] = race_scene['race_conditions']
        meta['request'].update(race_seed=race_seed, race_effects=race_effects or 'both')
        source = 'simulation/webots/mecanum/race_conditions.py'
        meta['source_sha256'][source] = hashlib.sha256((ROOT/source).read_bytes()).hexdigest()
    if start is not None: meta['request']={'start':start, 'goal':goal, 'lidar':lidar,'require_coverage':require_coverage,'lidar_mount':lidar_mount,'motion_profile':motion_profile,'handling_lidar':handling_lidar,'lidar_model':lidar_model,'lidar_position':lidar_position}
    for name in ('lidar_model.py','ld19p.py','actuator_topology.py'):
        key='simulation/webots/mecanum/'+name
        meta['source_sha256'][key]=hashlib.sha256((ROOT/key).read_bytes()).hexdigest()
    # The simulation imports these deployable algorithms through compatibility modules.
    for name in ("kinematics", "planner", "ld19p", "axis_odometry", "station_lidar_match",
                 "raw_window", "task_plan", "vision", "mission"):
        source = f"raspberry_pi/{name}.py"
        meta["source_sha256"][source] = hashlib.sha256((ROOT / source).read_bytes()).hexdigest()
    started_at=time.time()
    if gui:
        command=[str(runtime.webots_exe),'--port='+port,'--batch','--mode=realtime','--stdout','--stderr',str(paths['world'])]
        for name in ('simulation/webots/mecanum/interactive.py',
                     'simulation/webots/plugins/robot_windows/mecanum_control/mecanum_control.js',
                     'simulation/webots/plugins/robot_windows/mecanum_control/mecanum_control.html'):
            meta['source_sha256'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
        meta.update(status='interactive',command=command)
        meta['request']['gui']=True
        # The controller can start reading this before Popen returns.
        (folder/'run_meta.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        with (folder/'webots_stdout.log').open('wb') as out,(folder/'webots_stderr.log').open('wb') as err:
            child=subprocess.Popen(command,cwd=ROOT,env=env,stdout=out,stderr=err)
        meta.update(status='interactive',pid=child.pid,command=command)
        meta['request']['gui']=True
        (folder/'run_meta.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        return meta
    try:
        with (folder/'webots_stdout.log').open('wb') as out,(folder/'webots_stderr.log').open('wb') as err:
            completed=subprocess.run(command,cwd=ROOT,env=env,stdout=out,stderr=err,timeout=timeout)
        meta['returncode']=completed.returncode
        result_path=folder/'result.json'
        result=json.loads(result_path.read_text(encoding='utf-8'))
        names={'forward','backward','strafe_left','strafe_right','turn_ccw','turn_cw','corridor_400mm','forbidden_guard','edge_guard','obstacle_guard','stop_hold','continuous_waypoints'}
        names.update({'planned_forbidden_detour','planned_obstacle_detour','planned_pose_goal','planner_rejection'})
        names.update({'lidar_unknown_obstacle','lidar_stale_stop','lidar_invalid_stop'})
        names.update({'coverage_forward_stop','coverage_reverse_stop','coverage_strafe_stop','coverage_yaw_stop'})
        names.add('encoder_imu_odometry')
        if start is not None: names={'lidar_route' if lidar else 'planned_route'}
        if handling: names={'handling_episode'}
        if handling_lidar_probe: names={'handling_lidar_probe'}
        checks=[completed.returncode==0,result_path.stat().st_mtime>=started_at-1,result.get('job_id')==job,result.get('scene_sha256')==scene_hash,result.get('world_sha256')==world_hash,result.get('started_unix',0)>=started_at-1,result.get('status')=='ok',len(result.get('trials',[]))==len(names),{t['name'] for t in result.get('trials',[])}==names,all(t.get('ok') for t in result.get('trials',[])),result.get('geometry',{}).get('ok') is True]
        checks.append(result.get('wheel_attachments',{}).get('ok') is True)
        if handling and referee_time_limit_s is not None:
            checks.append(all(t.get("referee",{}).get("passed") is True for t in result.get("trials",[])))
        meta['status']='succeeded' if all(checks) else 'failed'
        meta['result']=result
    except subprocess.TimeoutExpired:
        meta['status']='timeout'
        meta['error']='Only this child process was terminated after timeout'
    except Exception as exc:
        meta['error']=repr(exc)
    meta['wall_time_s']=time.time()-started_at
    (folder/'run_meta.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return meta

def main():
    if sys.argv[1:2] == ["lx01"]:
        from simulation.webots.mecanum.lx01_run import main as run_lx01
        return run_lx01(sys.argv[2:])
    parser=argparse.ArgumentParser(description=__doc__, epilog="Use lx01 [--gui] for the articulated STEP vehicle.")
    parser.add_argument('--generate-only',action='store_true')
    parser.add_argument('--timeout',type=float,default=120)
    from simulation.webots.mecanum.motion_profile import PROFILES
    parser.add_argument("--motion-profile",choices=tuple(PROFILES),default="baseline",help="Simulated motion and actuator speed limits")
    parser.add_argument('--start', nargs=3, type=float, metavar=('X_M','Y_M','YAW_RAD'))
    parser.add_argument('--goal', nargs=3, type=float, metavar=('X_M','Y_M','YAW_RAD'))
    parser.add_argument('--plan-only', action='store_true', help='Plan offline without starting Webots')
    parser.add_argument('--lidar', action='store_true', help='Discover obstacles from actual lidar and replan online')
    parser.add_argument('--require-coverage',action='store_true',help='Stop unless the projected body sweep has fresh free-space observations')
    parser.add_argument('--lidar-model',choices=('generic','stl19p'),default='stl19p',help='One STL-19P by default; generic retains legacy multi-sensor experiments')
    parser.add_argument('--lidar-position',nargs=3,type=float,metavar=('X_M','Y_M','Z_M'),help='Candidate body-frame sensor origin; actual installation is pending')
    parser.add_argument('--lidar-mount',choices=('front_low','front_clear','roof_front','roof_center','corner_low'),default='front_low',help='Experimental simulated lidar mounting position')
    parser.add_argument("--station-policy", choices=tuple(SKIPPED_STOPS), default="all",
                        help="Select all stops, omit one zone with or without its observation waypoint, or use work stops only")
    parser.add_argument("--station-lidar",action="store_true",help="Drive on wheel/IMU odometry, stop and deploy the STL-19P for surveyed rim fixes")
    parser.add_argument("--handling-lidar",action="store_true",help="Use actual low-plane lidar, observed obstacle maps and mandatory sweep coverage during handling")
    parser.add_argument('--handling',action='store_true',help='Run camera/arm/tray/transport episode in the existing world (ideal latch, stationary raw fixture)')
    parser.add_argument('--gui',action='store_true',help='Open interactive manual/automatic handling Robot Window; remains open after tasks')
    parser.add_argument('--handling-lidar-probe',action='store_true',help='Probe handling-world lidar coverage and safety gate without running arm navigation')
    parser.add_argument('--items',type=int,choices=(1,2,3),default=1,help='First-batch items carried together in handling mode')
    parser.add_argument('--batches',type=int,choices=(1,2),default=1,help='Two requires --handling --items 3 and official four-group task')
    parser.add_argument('--raw-turntable',action='store_true',help='Rotate/dwell ideal raw carrier; controller learns stop windows from images')
    parser.add_argument('--turn-period',type=float,default=8.,help='6..10 seconds per revolution')
    parser.add_argument('--turn-dwell',type=float,default=12.,help='Assumed dwell 0..30s, venue value unknown; zero is a continuous-motion rejection case')
    parser.add_argument('--turn-direction',type=int,choices=(-1,1),default=1)
    parser.add_argument('--turn-stop-offset',type=float,default=.17,help='Experimental stop error in radians')
    parser.add_argument('--bridge-drop-start',type=int,default=None,help='Inject dropped motion frames from this sequence')
    parser.add_argument('--bridge-drop-count',type=int,default=0,help='Number of consecutive motion frames to drop')
    parser.add_argument('--bridge-corrupt-seq',type=int,default=None,help='Inject CRC corruption at this motion sequence')
    parser.add_argument('--bridge-duplicate-seq',type=int,default=None,help='Deliver one motion frame twice at this sequence')
    parser.add_argument('--referee-time-limit',type=float,default=None,help='Optional simulation-time limit for the independent referee')
    parser.add_argument('--task-code',default='123+321',help='Fixture QR content, read by the controller from camera images')
    parser.add_argument('--task-seed',type=int,default=None,help='Deterministically generate a legal official four-group task')
    parser.add_argument('--race-seed', type=int, help='Repeatable wheel slip and venue lighting for the handling fixture')
    parser.add_argument('--race-effects', choices=EFFECTS, help='slip/lighting/both reproduce the original profiles; drive adds ground dynamics, wrist adds delayed shaded frames, full combines all effects')
    args=parser.parse_args()
    if args.station_policy != "all" and not args.station_lidar:
        parser.error("alternative station policies require --station-lidar")
    if args.station_lidar and (not (args.handling or args.gui) or args.handling_lidar or args.lidar_model != 'stl19p' or args.lidar_position or args.lidar_mount != 'front_low'):
        parser.error('--station-lidar requires --handling or --gui with the pivot-mounted STL-19P')
    if args.race_seed is not None and not (args.handling or args.gui):
        parser.error('--race-seed requires --handling or --gui')
    if args.race_effects is not None and args.race_seed is None:
        parser.error('--race-effects requires --race-seed')
    if args.gui:
        if args.handling_lidar_probe or args.start is not None or args.lidar or args.require_coverage or args.plan_only or args.generate_only:
            parser.error('--gui cannot combine with bounded navigation/handling/probe/generation modes')
        args.handling=True
    raw_turntable=None
    bridge_fault=None
    if args.bridge_drop_start is not None or args.bridge_drop_count or args.bridge_corrupt_seq is not None or args.bridge_duplicate_seq is not None:
        if not args.handling:parser.error('bridge fault injection requires --handling')
        from simulation.webots.mecanum.bridge import FaultInjector
        bridge_fault={'drop_start':args.bridge_drop_start,'drop_count':args.bridge_drop_count,'corrupt_seq':args.bridge_corrupt_seq,'duplicate_seq':args.bridge_duplicate_seq}
        try:FaultInjector(**bridge_fault)
        except ValueError as exc:parser.error(str(exc))
    if args.raw_turntable:
        if not args.handling:parser.error('--raw-turntable requires --handling')
        from simulation.webots.mecanum.raw_turntable import TurntableMotion
        raw_turntable={'period_s':args.turn_period,'dwell_s':args.turn_dwell,'direction':args.turn_direction,'stop_offset_rad':args.turn_stop_offset}
        try:TurntableMotion(**raw_turntable)
        except ValueError as exc:parser.error(str(exc))
    if args.batches==2 and (not args.handling or args.items!=3):parser.error('--batches 2 requires --handling --items 3')
    if args.handling and args.handling_lidar_probe: parser.error('--handling and --handling-lidar-probe are mutually exclusive')
    if args.handling_lidar_probe and (args.start is not None or args.lidar or args.plan_only or args.generate_only): parser.error('--handling-lidar-probe cannot combine with navigation/generation modes')
    if args.handling and (args.start is not None or args.lidar or args.plan_only or args.generate_only): parser.error('--handling cannot combine with navigation/generation modes')
    if not math.isfinite(args.timeout) or not 1<=args.timeout<=600: parser.error('timeout must be 1..600 seconds')
    if (args.start is None) != (args.goal is None): parser.error('--start and --goal are required together')
    if args.start is not None and not all(math.isfinite(v) for v in (*args.start,*args.goal)):
        parser.error('poses must be finite')
    if args.plan_only and args.start is None: parser.error('--plan-only requires --start and --goal')
    if args.lidar and (args.start is None or args.plan_only or args.generate_only): parser.error('--lidar requires start/goal and cannot use offline/generation modes')
    if args.require_coverage and not args.lidar: parser.error('--require-coverage requires --lidar')
    if args.generate_only and (args.plan_only or args.start is not None): parser.error('--generate-only cannot be combined with a navigation request')
    if args.plan_only:
        from simulation.webots.mecanum.planner import Planner
        from simulation.webots.mecanum.scene import fixture_layout
        from simulation.webots.mecanum.core import load_robot
        from simulation.webots.arena.model import load_config
        layout, _ = fixture_layout(load_config())
        result = Planner(layout, load_robot()['params']).plan(args.start, args.goal)
        print(json.dumps(result, indent=2))
        return 0 if result['status']=='ok' else 1
    if args.generate_only:
        paths,scene_hash,world_hash=generate(ROOT/'simulation/webots',lidar_model=args.lidar_model,lidar_mount=args.lidar_mount,lidar_position=args.lidar_position)
        print(json.dumps({'status':'generated',**{k:str(v) for k,v in paths.items()},'scene_sha256':scene_hash,'world_sha256':world_hash},indent=2))
        return 0
    if args.referee_time_limit is not None and not args.handling: parser.error('--referee-time-limit requires --handling')
    if args.task_seed is not None and not args.handling: parser.error('--task-seed requires --handling')
    meta=run(args.timeout, start=args.start, goal=args.goal, lidar=args.lidar,require_coverage=args.require_coverage,lidar_mount=args.lidar_mount,
             handling=args.handling,handling_lidar_probe=args.handling_lidar_probe,items=args.items,task_code=args.task_code,batches=args.batches,raw_turntable=raw_turntable,bridge_fault=bridge_fault,referee_time_limit_s=args.referee_time_limit,task_seed=args.task_seed,gui=args.gui,motion_profile=args.motion_profile,handling_lidar=args.handling_lidar,lidar_model=args.lidar_model,lidar_position=args.lidar_position,
             race_seed=args.race_seed, race_effects=args.race_effects, station_lidar=args.station_lidar, station_policy=args.station_policy)
    print(json.dumps(meta,ensure_ascii=False,indent=2))
    return 0 if meta['status'] in ('succeeded','interactive') else 1

if __name__=='__main__': raise SystemExit(main())
