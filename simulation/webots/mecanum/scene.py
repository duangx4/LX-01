"""Self-contained ideal-motion test rig with real wheel joints and encoders."""
from __future__ import annotations
import copy
import hashlib
import json
import math
import shutil
from pathlib import Path
from ..arena.model import load_config, canonical_json_bytes
from ..arena.layout import build_layout, Obstacle, assert_obstacles_legal, effective_config
from ..arena.semantic import build_semantic_map
from ..arena.world import build_world, _box_shape, _cylinder_shape, _vec, _indent
from .core import load_robot
from .station_policy import SKIPPED_STOPS
from .race_conditions import apply_lighting, make_conditions
from .lidar_model import profile as lidar_profile
from . import lidar_mount as pivot

ROOT = Path(__file__).resolve().parents[3]

def fixture_layout(arena):
    layout = build_layout(arena, seed=42, obstacle_count=1)
    # Deliberately fixed acceptance fixture; never claimed as the competition draw.
    obstacles = (Obstacle(0, .85, .85, .025, .1, 42),)
    assert_obstacles_legal(layout, obstacles)
    layout.obstacles = obstacles
    return layout, obstacles

def car_node(robot, *, handling=False, lidar_translation=(.155, 0., .09), motion_profile="baseline", lidar_model="generic", slip=False, station_lidar=False):
    p = robot['params']
    children = []
    if handling:
        from .manipulation_scene import arm_node
        children.append(arm_node(motion_profile))
    children.append('InertialUnit { name "navigation_imu" }')
    if lidar_model == 'stl19p':
        spec=lidar_profile(lidar_model)
        transform = "translation " + " ".join(f"{v:g}" for v in lidar_translation)
        if station_lidar:
            transform = f"translation {_vec(pivot.SENSOR_OFFSET)}\n  rotation 0 0 1 {pivot.ZERO_YAW}"
        lidar = f'''Lidar {{
  {transform}
  name "navigation_lidar"
  horizontalResolution {spec["horizontal_resolution"]}
  fieldOfView {2*math.pi}
  verticalFieldOfView 0.001
  numberOfLayers 1
  near 0.001
  minRange 0.001
  maxRange {spec["max_range_m"]}
  projection "cylindrical"
}}'''
        children.append(pivot.joint_node(lidar) if station_lidar else lidar)
    else:
        children.append(f'''Lidar {{
      translation {lidar_translation[0]:g} {lidar_translation[1]:g} {lidar_translation[2]:g}
      name "navigation_lidar"
      horizontalResolution 720
      fieldOfView 6.283185307179586
      verticalFieldOfView 0.001
      numberOfLayers 1
      near 0.01
      minRange 0.02
      maxRange 2.5
      projection "cylindrical"
    }}''')
        # A paired rear scan is used only when the strict coverage experiment is
        # enabled.  It gives a front-mounted 2-D sensor a physically explicit
        # rear blind-side counterpart; the default navigation map still consumes
        # both point clouds through the same observation-only path.
        children.append('''Lidar {
      translation -0.155 0 0.09
      name "navigation_lidar_rear"
      horizontalResolution 720
      fieldOfView 6.283185307179586
      verticalFieldOfView 0.001
      numberOfLayers 1
      near 0.01
      minRange 0.02
      maxRange 2.5
      projection "cylindrical"
    }''')
        if tuple(lidar_translation)==(.12,.11,.085):
            children[-1]=children[-1].replace("translation -0.155 0 0.09","translation -0.12 -0.11 0.085")
            rear_source=children[-1]
            for name,offset in (("navigation_lidar_fr","0.12 -0.11 0.085"),("navigation_lidar_rl","-0.12 0.11 0.085")):
                children.append(rear_source.replace("translation -0.12 -0.11 0.085","translation "+offset).replace("navigation_lidar_rear",name))
            rotations={"navigation_lidar":math.pi/4,"navigation_lidar_rear":-3*math.pi/4,
                       "navigation_lidar_fr":-math.pi/4,"navigation_lidar_rl":3*math.pi/4}
            for index,source in enumerate(children):
                for name,yaw in rotations.items():
                    if ('name "'+name+'"') in source:
                        children[index]=source.replace("Lidar {","Lidar { rotation 0 0 1 "+str(yaw),1).replace("fieldOfView 6.283185307179586","fieldOfView "+str(1.5*math.pi))
    children.append(f'Transform {{ translation 0 0 {p["height_m"]-.03} children [\n' + _box_shape((.8*p['wheelbase_m'], .75*p['track_m'], .06), (.12,.45,.72)) + '\n] }')
    children.append('Transform { translation 0 0 .065 children [\n' + _box_shape((.23,.17,.012),(.22,.25,.28)) + '\n] }')
    # Orange nose distinguishes forward from lateral movement.
    children.append(f'Transform {{ translation {p["length_m"]/2-.025} 0 {p["height_m"]-.004} children [\n' + _box_shape((.025,.075,.008), (1,.45,.03)) + '\n] }')
    for name, sx, sy in [('fl',1,1),('fr',1,-1),('rl',-1,1),('rr',-1,-1)]:
        x,y,r = sx*p['wheelbase_m']/2,sy*p['track_m']/2,p['wheel_radius_m']
        # Fixed bearing/axle is attached to the chassis, not the rotor.
        children.append(f'Transform {{ translation {_vec((x,sy*(p["track_m"]/2-p["wheel_width_m"]/2-.009),r))} children [\n' + _box_shape((.025,.018,.035),(.35,.38,.42)) + '\n] }')
        children.append(f'Transform {{ translation {_vec((x,y-sy*.006,r))} rotation 1 0 0 1.570796327 children [\n' + _cylinder_shape(.006,p['wheel_width_m']+.012,(.65,.68,.7)) + '\n] }')
        tire = 'Transform { rotation 1 0 0 1.570796327 children [\n' + _cylinder_shape(r*.70,p['wheel_width_m']*.80,(.17,.19,.22)) + '\n] }'
        # Eight mirrored diagonal roller visuals; contact/slip is still ideal.
        rollers = []
        for index in range(8):
            angle = index*math.pi/4
            rollers.append(f'Transform {{ rotation 0 1 0 {angle} children [ Transform {{ translation {r*.80} 0 0 rotation 1 0 0 {sx*sy*math.pi/4} children [ Shape {{ appearance PBRAppearance {{ baseColor .055 .065 .075 roughness .85 metalness 0 }} geometry Sphere {{ radius 1 subdivision 2 }} }} ] scale {_vec((r*.20,p["wheel_width_m"]*.44,r*.20))} }} ] }}')
        # Contrasting radial strips show rotor angle.
        strips = []
        for angle in (0,math.pi/2):
            strips.append(f'Transform {{ translation 0 {sy*(p["wheel_width_m"]/2-.001)} 0 rotation 0 1 0 {angle} children [\n' + _box_shape((r*1.5,.002,.006),(.85,.85,.8)) + '\n] }')
        children.append(f'''DEF WHEEL_{name.upper()} HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 1 0 anchor {_vec((x,y,r))} }}
  device [
    # Webots kinematic mode also caps acceleration by maxTorque; this is
    # a solver limit here, not a claim about the real motor torque.
    RotationalMotor {{ name "wheel_{name}" maxVelocity {p['max_wheel_rad_s']} maxTorque {p['wheel_acceleration_rad_s2']} acceleration {p['wheel_acceleration_rad_s2']} }}
    PositionSensor {{ name "encoder_{name}" }}
  ]
  endPoint DEF ROTOR_{name.upper()} Solid {{
    translation {_vec((x,y,r))}
    children [
{_indent(tire+chr(10)+chr(10).join(rollers+strips),6)}
    ]
    name "wheel_{name}_ideal_rotor"
    # Both parent and endpoint are kinematic: never mix a teleported
    # chassis with independently integrated dynamic wheel bodies.
  }}
}}''')
    description = "Encoder-driven kinematics, no roller contact or slip simulation. All dimensions assumed."
    if slip:
        description = "Encoder-driven kinematics with seeded effective wheel travel. All dimensions assumed."
    x,y,yaw = robot['gui_start_pose']
    return f'''DEF MECANUM_BASE Solid {{
  translation {x} {y} 0
  rotation 0 0 1 {yaw}
  children [
{_indent(chr(10).join(children),4)}
  ]
  name "ideal_mecanum_chassis"
  description "{description}"
  boundingObject Transform {{ translation 0 0 {p['height_m']/2} children [ Box {{ size {_vec((p['length_m'],p['width_m'],p['height_m']))} }} ] }}
}}'''

def generate(destination, robot_path=None, *, handling=False, task_code='123+321',batches=1,raw_turntable=None,lidar_mount='front_low',motion_profile="baseline",handling_lidar=False,lidar_model="generic",lidar_position=None,race_seed=None,race_effects="both",station_lidar=False,station_policy="all"):
    from .motion_profile import get_profile
    if station_policy not in SKIPPED_STOPS or (station_policy != "all" and not station_lidar):
        raise ValueError("station policy requires station lidar and a valid choice")
    if station_lidar and (not handling or lidar_model != 'stl19p' or lidar_position is not None or lidar_mount != 'front_low' or handling_lidar):
        raise ValueError('station lidar requires handling, its CAD mount and a single STL-19P in station mode')
    if race_seed is not None and not handling:
        raise ValueError('race conditions require the handling fixture')
    if race_seed is None and race_effects != 'both':
        raise ValueError('race effects require a race seed')
    conditions = make_conditions(race_seed, race_effects) if race_seed is not None else None
    slip = conditions is not None and race_effects in ('both', 'slip', 'drive', 'brake', 'lateral', 'full')
    profile=get_profile(motion_profile)
    sensor_profile=lidar_profile(lidar_model)
    if raw_turntable is not None:
        from .raw_turntable import TurntableMotion
        TurntableMotion(**raw_turntable)
        if not handling:raise ValueError('raw turntable requires handling mode')
    if batches not in (1,2):raise ValueError('batches must be 1 or 2')
    if batches==2:
        from .task_plan import competition_task
        competition_task(task_code)
        if not handling:raise ValueError('two batches require handling mode')
    lidar_mounts={
        'front_low':(.155,0.,.09),
        'front_clear':(.205,0.,.09),
        'roof_front':(.105,0.,.18),
        'roof_center':(0.,0.,.18),
        "corner_low":(.12,.11,.085),
    }
    if lidar_mount not in lidar_mounts:raise ValueError('unknown lidar mount')
    lidar_translation=lidar_mounts[lidar_mount]
    if lidar_model == 'stl19p' and lidar_mount == 'corner_low':
        raise ValueError('corner_low is a four-sensor experiment; choose a single mount')
    if lidar_position is not None:
        if lidar_model != 'stl19p':
            raise ValueError('custom position is supported for the single STL-19P only')
        if len(lidar_position)!=3 or not all(math.isfinite(v) for v in lidar_position) or lidar_position[2]<=0:
            raise ValueError('lidar position must be finite XYZ with positive height')
        lidar_translation=tuple(lidar_position)
    dest = Path(destination).resolve()
    robot = load_robot() if robot_path is None else load_robot(robot_path)
    if handling:
        robot["params"]["max_linear_m_s"]=max(robot["params"]["max_linear_m_s"],
                                             profile.get("travel_linear_m_s", profile["linear_m_s"]))
    arena = copy.deepcopy(load_config())
    if handling:
        # Resolve contact with the material's 8 mm collars inside each 32 ms control cycle.
        arena['params']['basic_time_step_ms'].update(
            value=4, source="Webots handling fixture", note="Physics substep; controller period 32 ms.")
    # Training cameras have enough coverage for the off-field turntable.
    arena['params']['camera_top_height_m']['value'] = 3.5
    arena['params']['robot_length_m']['value'] = robot['params']['length_m']
    arena['params']['robot_width_m']['value'] = robot['params']['width_m']
    arena['params']['robot_height_m']['value'] = robot['params']['height_m']
    layout, obstacles = fixture_layout(arena)
    scene = {'schema':'car_mecanum_scene/v1','robot':robot,'arena':arena,'obstacle_fixture':'fixed acceptance obstacle at (0.85,0.85), not random competition draw','model':'encoder-driven ideal planar kinematics; collision guard, no contact dynamics','robot_model_revision':'kinematic-mounted-rollers-lidar-imu-v4', 'navigation_lidar': {'mount':lidar_mount,'translation_m': list(lidar_translation), 'horizontal_resolution':720, 'max_range_m':2.5, 'scope':'generic simulated lidar, no D500 calibration'}, 'navigation_lidar_rear': {'translation_m': [-.155,0.,.09], 'horizontal_resolution':720, 'max_range_m':2.5, 'scope':'paired generic simulated lidar for strict coverage experiment'}, 'navigation_imu':{'scope':'generic ideal heading, no HWT101 calibration'}}
    if lidar_mount=="corner_low":
        scene["navigation_lidar_rear"]["translation_m"]=[-.12,-.11,.085]
        scene["navigation_lidar"].update(yaw_rad=math.pi/4,field_of_view_rad=1.5*math.pi)
        scene["navigation_lidar_rear"].update(yaw_rad=-3*math.pi/4,field_of_view_rad=1.5*math.pi)
        scene["navigation_lidar_additional"]=[
            {"name":"navigation_lidar_fr","translation_m":[.12,-.11,.085],"yaw_rad":-math.pi/4,"field_of_view_rad":1.5*math.pi},
            {"name":"navigation_lidar_rl","translation_m":[-.12,.11,.085],"yaw_rad":3*math.pi/4,"field_of_view_rad":1.5*math.pi}]
    if lidar_model == 'stl19p':
        scene['navigation_lidar'].update(sensor_profile,field_of_view_rad=2*math.pi,yaw_rad=0.)
        scene.pop('navigation_lidar_rear',None)
        scene['lidar_installation']={'count':1,'confirmed_by_user':True,'position_status':'candidate_not_measured'}
        if station_lidar:
            x, y, z, yaw = pivot.extrinsics(0.)
            scene['navigation_lidar'].update(mount='lx01_eccentric_servo', translation_m=[x,y,z], yaw_rad=yaw)
            scene['lidar_installation'].update(position_status='CAD pivot, simulated feedback and assumed stroke',
                                               deployment_target_rad=pivot.DEFAULT_DEPLOY_RAD)
    else:
        for key in ('navigation_lidar','navigation_lidar_rear'):
            scene[key].update(sensor_profile)
    if handling:
        import qrcode
        from .vision import parse_task
        material_codes=sorted(parse_task(task_code)[0])
        texture=dest/'textures/task.png'
        texture.parent.mkdir(parents=True,exist_ok=True)
        from PIL import Image
        qrcode.make(task_code,box_size=12,border=4).resize((512,512),Image.Resampling.NEAREST).save(texture)
        scene['robot_model_revision']='kinematic-turntable-handling-v9'
        scene['handling']={'revision':'articulated-three-slot-v2','task_code_fixture':task_code,
            'material_codes':material_codes,'transport':'batch','tray_radius_m':.098,
            'batches':batches,'object_ids':material_codes+([c+6 for c in material_codes] if batches==2 else []),
            'qr_size_m':.08,
            'motion_profile':profile,
            "lidar_navigation":bool(handling_lidar),
            'raw_turntable':raw_turntable,
            'replenishment':'explicit environment loading after first batch staging; creates second copies, never teleports existing items' if batches==2 else None,
            'tray_center_body_m':[-.04,0.,.132],'slot_radius_m':.052,
            'turntable':'configurable rotation/dwell with ideal raw-material retention; image-only observed pickup windows' if raw_turntable else 'stationary pick fixture, not competition rotating pickup',
            'arm':'assumed dimensions, kinematic joints, explicit ideal rigid grasp and tray retention; dynamic free blocks and release/settling',
            'navigation':('rule geometry plus observed lidar map; mandatory coverage' if handling_lidar else 'known map, no coverage guarantee')+'; encoder/IMU estimator drives feedback'}
    if station_lidar:
        scene['handling'].update(station_lidar=True, station_policy=station_policy)
        scene['handling']['navigation'] = 'known map, encoder/IMU travel, stopped single-lidar fixes'
    if conditions is not None:
        scene['race_conditions'] = conditions
        if conditions.get('drive'):
            scene['model'] = 'encoder-driven chassis with local lateral slip and first-order traction and braking response'
        elif slip:
            scene['model'] = 'encoder-driven planar kinematics with seeded effective wheel travel and swept chassis guard'
    from .actuator_topology import profile as actuator_profile
    scene['actuator_topology'] = actuator_profile()
    scene_hash = hashlib.sha256(canonical_json_bytes(scene)).hexdigest()
    world = build_world(layout, obstacles, config_sha256=scene_hash)
    world = world.replace('controller "arena_supervisor"','controller "mecanum_supervisor"\n  window "mecanum_control"').replace('title "car_arena"','title "car_mecanum_ideal"')
    ending = '\n  ]\n}\n'
    if not world.endswith(ending):
        raise ValueError('Unexpected arena rig structure')
    world = world[:-len(ending)] + '\n' + _indent(car_node(robot,handling=handling,lidar_translation=lidar_translation,motion_profile=motion_profile,lidar_model=lidar_model,slip=slip,station_lidar=station_lidar),4) + ending
    if handling:
        from .manipulation_scene import augment
        world=augment(world,layout,texture,material_codes,raw_turntable)
        world=apply_lighting(world, conditions)
        world=world.replace('QR board is a visual placeholder only; no decoding is implemented',
            'Optional handling fixture: real QR/image decoding, ideal rigid grasp and retained tray, stationary raw disc')
    world_hash = hashlib.sha256(world.encode()).hexdigest()
    semantic = build_semantic_map(arena,layout,obstacles,config_sha256=scene_hash,world_sha256=world_hash,world_file='worlds/car_mecanum.wbt')
    semantic['mecanum_model'] = scene['model']
    if handling:
        semantic['handling_model']=scene['handling']
        for item,code in zip(semantic['raw_material']['materials'],material_codes):
            item.update(color_code=code,color_name=layout.colors[str(code)]['name'],rgb=layout.colors[str(code)]['rgb'])
        semantic['raw_material'].update(period_s=None,motion_model='stationary pick fixture',
            dwell_note='Stationary experimental fixture; competition rotation/dwell is not simulated.')
        if raw_turntable:
            semantic['raw_material'].update(period_s=raw_turntable.get('period_s',8.),
                motion_model='rotating ideal material carrier',experimental_motion=raw_turntable,
                dwell_note='Experimental dwell/phase/direction; venue values unknown. Image learner receives none of these settings.')
        semantic['qr_board'].update(kind='decodable_texture_fixture',decoder_implemented=True,
            note='Valid local QR texture. decoded remains false at generation; actual camera decoding is a runtime result.')
        semantic['assumptions']['dwell_rule']['note']='Stationary experimental fixture; no competition rotation/dwell claim.'
        semantic['assumptions']['qr_board']['note']='Assumed mounting and size; actual QR texture with camera decoder.'
        semantic['scope_notes']=[scene['model'],scene['handling']['arm'],scene['handling']['navigation'],
            'Optional two-batch same-colour stacking; explicit experimental replenishment; no full competition referee.',
            'Chassis envelope is checked; complete arm/sensor 3D swept collision remains unverified.',
            sensor_profile['scope']+'; generic IMU, no hardware calibration or acceptance.']
    paths = {'world':dest/'worlds/car_mecanum.wbt','scene':dest/'mecanum/scene.json','map':dest/'mecanum/semantic_map.json'}
    for path in paths.values(): path.parent.mkdir(parents=True,exist_ok=True)
    paths['world'].write_text(world,encoding='utf-8',newline='\n')
    paths['scene'].write_text(json.dumps(scene,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    paths['map'].write_text(json.dumps(semantic,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    panel_source = ROOT/'simulation/webots/plugins/robot_windows/mecanum_control'
    panel_dest = dest/'plugins/robot_windows/mecanum_control'
    if panel_dest.resolve() != panel_source.resolve():
        shutil.copytree(panel_source,panel_dest,dirs_exist_ok=True)
    return paths, scene_hash, world_hash
