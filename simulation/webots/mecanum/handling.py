"""Bounded camera/arm/transport episode using the existing ideal chassis.

Controller observations: device images, joint encoders, wheel encoders, IMU.
Supervisor object positions are confined to Judge, never used to aim the arm.
"""
from __future__ import annotations
from collections import deque
from itertools import chain
import json
import math
import cv2
from raspberry_pi.mission import perform_task
from .vision import camera_bgr,dark_carrier_caps,decode_task,detect_blocks,project_down
from .odometry import Odometry
from .floor_localization import FloorLocalization
from .planner import Planner
from .core import waypoint_command
from .grasp_adapter import GraspAdapter
from .raw_window import MotionWindow
from .bridge import RaspberryPiEndpoint,STM32Endpoint,FaultInjector
from .bridge_replay import write_log
from .recovery import RecoveryController
from .timing import summarize as summarize_timing
from .referee import evaluate as referee_evaluate
from .arm_geometry import check_tool_clearance, workspace_summary


class HandlingFault(RuntimeError): pass
class RawWindowMissed(HandlingFault): pass
class HandlingCancelled(RuntimeError): pass


class Judge:
    """Truth-only scoring observer; its output cannot supply grasp coordinates."""
    def __init__(self, rig):
        self.rig=rig
        self.codes=tuple(rig.scene['handling'].get('material_codes',(1,2,3)))
        self.rows=[]
        self.tool=rig.s.getFromDef('ARM_TOOL')
        self.turntable=rig.s.getFromDef('TURNTABLE')
        self.nodes={}
        self.generation=None

    def sample(self,state,generation,codes,batch):
        # Reparenting replaces nodes. Refresh handles after each adapter
        # transition, rather than performing DEF lookups for every field.
        if generation!=self.generation:
            self.codes=tuple(codes)
            self.nodes={c:self.rig.s.getFromDef('TASK_BLOCK_'+str(c)) for c in self.codes}
            self.generation=generation
        def transform(node):
            matrix=node.getPose()
            return {'position':[matrix[i] for i in (3,7,11)],
                    'orientation':[matrix[r*4+c] for r in range(3) for c in range(3)]}
        base=transform(self.rig.base)
        self.rows.append({'time_s':self.rig.s.getTime(),'state':state,'batch':batch,
            'base_position':base['position'],'base_orientation':base['orientation'],
            'tool_position':self.tool.getPosition(),
            'turntable_orientation':self.turntable.getOrientation(),
            'blocks':{str(c):{**transform(node),'velocity':node.getVelocity()} for c,node in self.nodes.items()}})

    def placed(self,code,target,tolerance=.025):
        node=self.rig.s.getFromDef('TASK_BLOCK_'+str(code))
        p=node.getPosition()
        v=node.getVelocity()
        return {'position_m':p,'target_m':target,'error_m':math.dist(p,target),
                'speed_m_s':math.sqrt(sum(x*x for x in v[:3])),
                'ok':math.dist(p,target)<tolerance and math.sqrt(sum(x*x for x in v[:3]))<.015}

    def stacked(self,code,target):
        lower=self.rig.s.getFromDef('TASK_BLOCK_'+str(code))
        upper=self.rig.s.getFromDef('TASK_BLOCK_'+str(code+6))
        a,b=lower.getPosition(),upper.getPosition()
        lower_score=self.placed(code,(*target,.03))
        upper_score=self.placed(code+6,(*target,.09))
        separation=math.hypot(a[0]-b[0],a[1]-b[1])
        stable=(separation<.008 and abs(b[2]-a[2]-.06)<.003
                and lower.getOrientation()[8]>.99 and upper.getOrientation()[8]>.99)
        return {'lower':lower_score,'upper':upper_score,'centre_offset_m':separation,
                'height_separation_m':b[2]-a[2],'ok':lower_score['ok'] and upper_score['ok'] and stable}


def nearest_joint_angle(angle, current, limits):
    """Choose an equivalent commanded angle inside the joint's hard stops."""
    low, high = limits
    first = math.ceil((low-angle)/math.tau)
    last = math.floor((high-angle)/math.tau)
    return min((angle+k*math.tau for k in range(first,last+1)), key=lambda q:abs(q-current))


def slot_pose(index, angle, current_tray, limits):
    xy = (-.04 + .052*math.cos(angle), .052*math.sin(angle))
    tray = nearest_joint_angle(angle-math.pi-index*math.tau/3, current_tray, limits)
    return xy, tray


def retrieve_slot_pose(index, next_xy, q, limits, speeds):
    """Compare time to view the slot, pick at its centre, and reach the next ring."""
    near = math.copysign(math.radians(110), q["yaw"])
    options = [slot_pose(index, side, q["tray"], limits["tray"]) for side in (near, -near)]
    def travel(option):
        (x,y), tray = option
        radius = math.hypot(x,y)
        wrist_yaw = nearest_joint_angle(math.atan2(y,x), q["yaw"], limits["yaw"])
        next_yaw = nearest_joint_angle(math.atan2(next_xy[1], next_xy[0]), wrist_yaw, limits["yaw"])
        # 60 mm is the cylindrical tool's zero-extension radius. During the
        # first move, view() places the wrist 80 mm radially beyond this slot.
        pick_reach = radius-.06
        approach = max(abs(wrist_yaw-q["yaw"])/speeds["yaw"], abs(tray-q["tray"])/speeds["tray"],
                       abs(pick_reach+.08-q["reach"])/speeds["reach"], abs(.12-q["lift"])/speeds["lift"])
        # pick() permits heading out above 272 mm. put() finishes that rise.
        transfer = max(abs(next_yaw-wrist_yaw)/speeds["yaw"],
                       abs(math.hypot(*next_xy)-radius)/speeds["reach"], (.12-.092)/speeds["lift"])
        return approach+transfer
    return min(options, key=travel)


class Arm:
    LIMITS={'yaw':(-3.15,3.15),'lift':(-.12,.14),'reach':(0.,.36),'grip':(0.,.018),'tray':(-6.3,6.3)}
    def __init__(self,rig,tick):
        self.rig,self.tick=rig,tick
        self.motors={};self.sensors={};self.targets={}
        for key in self.LIMITS:
            name='tray_yaw' if key=='tray' else 'arm_'+key
            self.motors[key]=rig.actuators.bind(name, rig.s.getDevice(name))
            self.sensors[key]=rig.s.getDevice(name+'_sensor')
            self.sensors[key].enable(32)
            self.targets[key]=0.
            self.motors[key].setVelocity(self.motors[key].getMaxVelocity())
            self.motors[key].setPosition(0.)
        self.latch=rig.s.getDevice('grasp_latch')
        self.latch.enablePresence(32)
        self.camera=rig.s.getDevice('task_arm_camera');self.camera.enable(32)
        self.front=rig.s.getDevice('task_front_camera');self.front.enable(32)
        settings = (rig.race_conditions or {}).get("wrist")
        self.wrist_transport = None
        if settings:
            from .wrist_camera import WristCamera
            self.wrist_transport = WristCamera(settings, self.camera.getWidth())
        self.reobserve = rig.scene["handling"].get("motion_profile", {}).get("wrist_reobserve", False)
        self.feedback_handoffs = rig.scene["handling"].get("motion_profile", {}).get("feedback_handoffs", False)
        self.parallel_transfer = rig.scene["handling"].get("motion_profile", {}).get("arm_parallel_transfer", False)
        self.view_settled_s = 0.
        self.region=None
        self.geometry_checks=[]
        self.image_prefix=''
        self.raw_learner=MotionWindow(reuse_window=rig.scene["handling"].get("motion_profile", {}).get("reuse_raw_dwell",False))
        self.raw_deadline=None
        self.settled=False
        self.moves=[]
        self.payload_code=None
        self.settling_observations=[]

    def readings(self): return {k:s.getValue() for k,s in self.sensors.items()}

    def stop(self):
        for motor in self.motors.values(): motor.setVelocity(0.)

    def move(self, *, pass_lift=None, **targets):
        started=self.rig.s.getTime()
        if max(abs(v) for v in self.rig.last_command)>1e-9:
            raise HandlingFault('arm motion requires stopped chassis')
        for key,value in targets.items():
            low,high=self.LIMITS[key]
            if not math.isfinite(value) or not low<=value<=high: raise HandlingFault('joint_limit:'+key)
        candidate=dict(self.targets);candidate.update(targets)
        geometry=check_tool_clearance(candidate['yaw'],candidate['reach'],candidate['lift'])
        self.geometry_checks.append({'time_s':self.rig.s.getTime(),'targets':dict(candidate),**geometry})
        if not geometry['ok']:
            raise HandlingFault('arm_geometry:'+geometry['reason'])
        readings=self.readings()
        if self.settled and all(math.isfinite(readings[k]) and abs(readings[k]-v)<(.002 if k in ("yaw","tray") else .0007) for k,v in candidate.items()):
            self.targets=candidate
            self.moves.append({"time_s":started,"duration_s":0.,"targets":dict(candidate),"no_op":True})
            return
        self.settled=False
        stable_samples=0
        for key,value in targets.items():
            self.targets[key]=value;self.motors[key].setPosition(value)
        for _ in range(360):
            self.tick()
            if self.raw_deadline is not None and not self.latch.isLocked() and self.rig.s.getTime()>=self.raw_deadline:
                raise RawWindowMissed('raw_window_expired')
            readings=self.readings()
            if not all(math.isfinite(v) for v in readings.values()): raise HandlingFault('joint_nonfinite')
            swept=check_tool_clearance(readings["yaw"],readings["reach"],readings["lift"])
            if not swept["ok"]:
                raise HandlingFault("arm_sweep:"+swept["reason"])
            # A transfer can continue rising through its full setpoint while
            # XY or tray motion starts. Only the encoder acknowledges clearance.
            if pass_lift is not None and readings["lift"] >= pass_lift:
                self.moves.append({"time_s":started, "duration_s":self.rig.s.getTime()-started,
                                   "targets":dict(candidate), "pass_lift_m":pass_lift,
                                   "measured_lift_m":readings["lift"], "no_op":False})
                return
            if all(abs(readings[k]-v)<(.002 if k in ('yaw','tray') else .0007) for k,v in self.targets.items()):
                stable_samples+=1
                if stable_samples>=2:
                    self.settled=True
                    self.view_settled_s = self.rig.s.getTime()
                    self.moves.append({"time_s":started,"duration_s":self.rig.s.getTime()-started,"targets":dict(candidate),"no_op":False})
                    return
            else:
                stable_samples=0
        raise HandlingFault('joint_timeout')

    def aim(self,x,y,z, **axes):
        radius=math.hypot(x,y)
        raw=math.atan2(y,x)
        yaw=nearest_joint_angle(raw,self.sensors["yaw"].getValue(),self.LIMITS["yaw"])
        self.move(yaw=yaw,reach=radius-.06,lift=z-.18, **axes)

    def stow(self):
        self.move(lift=.12)
        self.move(reach=0.,yaw=-math.pi/6)

    def view(self,x,y, **axes):
        # Keep the palm outside the target's image silhouette. Looking exactly
        # along the tool centre hides part of the top and biases its centroid.
        radius=math.hypot(x,y)
        stand_off=radius+.08 if radius+.08<=.42 else radius-.08
        if radius<1e-6: raise HandlingFault('invalid_view_target')
        self.aim(x*stand_off/radius,y*stand_off/radius,.30, **axes)

    def capture_wrist(self):
        if self.wrist_transport:
            self.wrist_transport.capture(self.rig.s.getTime(), camera_bgr(self.camera), self.readings())

    def wrist_frame(self, after=None):
        now = self.rig.s.getTime()
        if self.wrist_transport:
            return self.wrist_transport.read(now, after)
        return now, camera_bgr(self.camera), self.readings()

    def observe(self,code,plane_z, *, stacked=False, after=None):
        frame = self.wrist_frame(max(self.view_settled_s, after or 0.))
        if frame is None:
            return None, None
        capture, image, q = frame
        radius_px = None
        dark_disc = (code == 5 and plane_z == .15 and self.rig.scene["handling"].get("raw_turntable")
                     and self.rig.scene["handling"].get("motion_profile", {}).get("dark_disc_view"))
        if stacked or dark_disc:
            focal = self.camera.getWidth() / (2 * math.tan(self.camera.getFov() / 2))
            camera_height = .18 + q['lift'] + .25
            radius_px = .015 * focal / (camera_height - plane_z)
        hits = detect_blocks(image, code, expected_cap_radius_px=radius_px if stacked else None)
        if dark_disc:
            hits = chain(hits, dark_carrier_caps(image, radius_px))
        for hit in hits:
            x,y=project_down(hit['center_px'],self.camera.getWidth(),self.camera.getHeight(),
                self.camera.getFov(),q['yaw'],.06+q['reach'],.18+q['lift'],plane_z)
            if self.region and math.hypot(x-self.region[0],y-self.region[1])>self.region[2]:continue
            return {'body_xy_m':[x,y],'plane_z_m':plane_z,'detection':hit,
                    'joint_state':q,'time_s':capture,'received_s':self.rig.s.getTime(),
                    **({'expected_cap_radius_px': radius_px} if stacked else {})},image
        return None,image

    def save_observation(self,observation,image,label):
        path=self.rig.run_dir/'images'/(self.image_prefix+label+'.png')
        if not cv2.imwrite(str(path),image):raise HandlingFault('image_write_failed')
        observation['image']=str(path)
        return observation

    def viewpoints(self, allow_reobserve):
        # A raised, unloaded wrist moves only after acquisition failed at the
        # previous settled viewpoint. Every retry restarts its image history.
        yield 0
        if allow_reobserve and self.reobserve:
            origin = self.readings()["yaw"]
            low, high = self.LIMITS["yaw"]
            for index, offset in enumerate((-.35, .35), start=1):
                yaw = origin + offset
                if low <= yaw <= high:
                    self.move(yaw=yaw)
                    yield index

    def locate(self,code,plane_z,label, *, allow_reobserve=False, require_cap=False):
        for view_index in self.viewpoints(allow_reobserve):
            requested = self.rig.s.getTime()
            for _ in range(12):
                self.tick()
                observation,image=self.observe(code,plane_z,stacked=require_cap,after=requested)
                if observation is not None:
                    observation["view_index"] = view_index
                    return self.save_observation(observation,image,label)
        label=self.image_prefix+label
        if image is not None:
            cv2.imwrite(str(self.rig.run_dir/'images'/(label+'_failed.png')),image)
        raise HandlingFault('colour_not_seen:'+str(code))

    def view_turntable(self):
        # The wrist lens is 160 mm to the side of the palm. Center its
        # optical axis over the mapped disc while the camera looks down from a
        # known position independent of the rotating materials.
        cx, cy, _ = self.region
        offset = .16
        radius = math.hypot(cx, cy)
        if radius <= offset:
            raise HandlingFault('turntable_view_unreachable')
        reach = math.sqrt(radius**2 - offset**2)
        yaw = math.atan2(cy, cx) - math.atan2(offset, reach)
        self.move(reach=reach-.06, yaw=yaw, lift=.12)

    def wait_raw_window(self,code, *, same_carrier=False):
        self.raw_learner.start_target(same_carrier=same_carrier)
        start=self.rig.s.getTime();previous=None;first=True
        missing_frames = 0
        while self.rig.s.getTime()-start<110.:
            for _ in range(3):self.tick()
            observation,image=self.observe(code,.15)
            now=self.rig.s.getTime()
            if observation is None:
                self.raw_learner.reset_observation()
            status = (self.raw_learner.observe(observation['time_s'], observation['body_xy_m'])
                      if observation else self.raw_learner.status(now))
            permit=self.raw_learner.permit(now)
            # Keep every fresh frame used to reacquire a different target
            # so that the stable interval can be replayed from its real images.
            window = self.raw_learner.known_window
            reacquiring = window and now < window[1] and self.raw_learner.stable_since is None
            if observation and (status['phase']!=previous or permit or reacquiring):
                self.save_observation(observation,image,f'raw_motion_{code}_{round(now*1000)}')
            missing_frames = missing_frames + 1 if observation is None else 0
            if missing_frames == 10 and image is not None:
                # One negative frame per sustained loss allows occlusion and
                # colour failures to be distinguished on the original exposure.
                path = self.rig.run_dir/'images'/(self.image_prefix+f'raw_missing_{code}_{round(now*1000)}.png')
                if not cv2.imwrite(str(path), image):
                    raise HandlingFault('image_write_failed')
            row={'time_s':now,'exposure_clock':True,'code':code,'reset':first,'observation':observation,'status':status,'permit':bool(permit)}
            with (self.rig.run_dir/'raw_motion_observations.jsonl').open('a',encoding='utf-8') as stream:
                stream.write(json.dumps(row)+'\n')
            first=False;previous=status['phase']
            if permit:return observation,permit
        raise HandlingFault('raw_observed_window_timeout')

    def lock_payload(self):
        self.latch.lock()
        for frames in range(1, 5):
            self.tick()
            if (self.feedback_handoffs or frames == 4) and self.latch.isLocked():
                return frames
        raise HandlingFault('grasp_lock_failed')

    def pick(self,code,plane_z,label,raw_window=None, *, allow_reobserve=False):
        observation=raw_window[0] if raw_window else self.locate(code,plane_z,label+'_observe',allow_reobserve=allow_reobserve)
        self.raw_deadline=raw_window[1]['deadline_s'] if raw_window else None
        x,y=observation['body_xy_m']
        self.view(x,y)
        # Refine from the settled camera after the first move (visual servo).
        refined=self.locate(code,plane_z,label+'_refine',allow_reobserve=allow_reobserve)
        # Refinement is acquired from the settled arm viewpoint. Its centroid
        # may differ from the stand-off observation because the palm occludes
        # the silhouette; only same-view before/fresh samples below can reject
        # motion.
        x,y=refined['body_xy_m']
        with (self.rig.run_dir/'handling_grasps.jsonl').open('a',encoding='utf-8') as stream:
            stream.write(json.dumps({'label':label,'initial':observation,'refined':refined})+'\n')
        # Outside a raw-motion window the final approach can start from a
        # clearance plane. Keep the held materials and the tray below the tool.
        approach_height = max(.24, plane_z+.05) if self.parallel_transfer and not raw_window else .30
        self.aim(x,y,approach_height)
        self.move(grip=0.)
        if raw_window:
            before=self.locate(code,plane_z,label+'_before_descent')
            for _ in range(4):self.tick()
            after=self.locate(code,plane_z,label+'_fresh_descent')
            elapsed=after['time_s']-before['time_s']
            # The palm partly masks the block in this final camera pose.
            # Compare motion at the SAME settled viewpoint; keep the earlier
            # unobstructed refinement as the aim point. Comparing centroids
            # across these viewpoints mistakes occlusion for object motion.
            if elapsed<=0 or math.dist(before['body_xy_m'],after['body_xy_m'])>.0008:
                raise RawWindowMissed('raw_image_motion_before_descent')
            if self.raw_deadline-self.rig.s.getTime()<2.5:
                raise RawWindowMissed('raw_window_too_short_for_descent')
            with (self.rig.run_dir/'raw_descent_authorizations.jsonl').open('a',encoding='utf-8') as stream:
                stream.write(json.dumps({'code':code,'before':before,'after':after,'window':raw_window[1],
                    'aim_observation':refined,
                    'deadline_s':self.raw_deadline,'remaining_s':self.raw_deadline-self.rig.s.getTime()})+'\n')
        self.move(lift=plane_z-.18+.002)
        self.move(grip=.014)
        if not self.latch.getPresence():
            if raw_window:raise RawWindowMissed('raw_grasp_presence_missing')
            raise HandlingFault('grasp_presence_missing')
        lock_wait_frames = self.lock_payload()
        self.raw_deadline=None
        if self.parallel_transfer:
            # At 272 mm tool height a 60 mm load clears tray loads (196 mm
            # nominal top) by 16 mm, before accounting for pose tolerances.
            self.move(lift=.12, pass_lift=.092)
        else:
            self.move(lift=.12)
        if self.feedback_handoffs and not self.latch.isLocked():
            raise HandlingFault('grasp_lost_during_lift')
        self.payload_code=code
        return {'initial':observation,'refined':refined,'presence':True,'locked':True,
                'lock_wait_frames':lock_wait_frames,'observed_window':raw_window[1] if raw_window else None}

    def put(self,x,y,top_z, *, stacked=False, cap_fallback=False):
        if not self.latch.isLocked(): raise HandlingFault('no_payload')
        self.aim(x,y,.30)
        self.move(lift=top_z-.18+.002)
        self.latch.unlock()
        released=self.rig.s.getTime()
        self.move(grip=0.)
        # Lift the open fingers clear of the deposit before moving toward the
        # offset camera pose. At adjacent stacked rings allow a full block of clearance.
        if self.parallel_transfer:
            self.move(lift=.12, pass_lift=min(.12, top_z+.075-.18))
        else:
            self.move(lift=.12)
        self.view(x,y)
        # Observe the released item at a fixed, settled camera viewpoint.
        # Image position and silhouette area must stay stable across frames;
        # Judge independently checks the resulting physical height/velocity.
        old_region=self.region
        self.region=(x,y,.045)
        for view_index in self.viewpoints(stacked):
            previous=None;stable_since=None
            for _ in range(64):
                self.tick()
                observation,image=self.observe(self.payload_code,top_z,stacked=stacked)
                if observation is None and image is not None and cap_fallback:
                    # On a coloured station the sidewall may merge with its
                    # background. Recheck the same exposure for a cap of the
                    # physical diameter at this layer's height.
                    observation,image=self.observe(self.payload_code,top_z,stacked=True)
                if (observation is not None and previous is not None and
                        ("expected_cap_radius_px" in observation) == ("expected_cap_radius_px" in previous)):
                    area=observation["detection"]["top_area_px"]
                    before=previous["detection"]["top_area_px"]
                    if math.dist(observation["body_xy_m"],previous["body_xy_m"])<.0008 and abs(area-before)<=max(2,before*.01):
                        if stable_since is None:stable_since=previous["time_s"]
                        if observation['time_s']-stable_since>=.128 and observation['time_s']-released>=.256:
                            observation["view_index"] = view_index
                            self.save_observation(observation,image,"settled_"+str(len(self.moves)))
                            self.settling_observations.append({"released_s":released,"stable_since_s":stable_since,"observation":observation,"code":self.payload_code})
                            break
                    else:stable_since=None
                else:stable_since=None
                previous=observation
            else:
                continue
            break
        else:
            path = self.rig.run_dir / "images" / f"{self.image_prefix}settle_failed_{self.payload_code}.png"
            if image is not None:
                cv2.imwrite(str(path), image)
            raise HandlingFault("release_visual_settle_timeout")
        self.region=old_region
        self.payload_code=None
        if self.latch.isLocked(): raise HandlingFault('release_failed')
        return observation


class Episode:
    def __init__(self,rig,items,bridge_fault=None,referee_time_limit_s=None):
        self.rig=rig;self.items=items;self.state='init';self.events=[];self.ledger={};self.odo=None
        (rig.run_dir/'images').mkdir(parents=True,exist_ok=True)
        self.judge=Judge(rig);self.arm=Arm(rig,self.tick)
        self.adapter=GraspAdapter(rig,self.arm.latch)
        self.arm.latch=self.adapter
        self.routes=[];self.placements=[];self.failure=None
        self.batch=1;self.batches=rig.scene['handling'].get('batches',1)
        self.stack_scores=[]
        self.pi_link=RaspberryPiEndpoint();self.stm_link=STM32Endpoint(watchdog_s=.160)
        self.bridge_fault=FaultInjector(**(bridge_fault or {}))
        self.bridge_last_reason=None
        self.bridge_records=[]
        self.recovery=RecoveryController()
        self.referee_time_limit_s=referee_time_limit_s
        from .motion_profile import get_profile
        self.motion=rig.scene["handling"].get("motion_profile",get_profile())
        self.scan_pose=None
        self.station = None
        if rig.scene['handling'].get('station_lidar'):
            from .station_lidar import StationLidar
            self.station = StationLidar(self)
        self.floor = None if self.station or rig.scene['handling'].get('lidar_navigation') else FloorLocalization(rig.layout)
        self.floor_observation_s = -1.
        self.floor_history = deque(maxlen=8)
        self.odometry_error = {'samples': 0, 'max_position_error_m': None, 'last_sample': None}
        self.failed_state = None
        self.observed_navigation=None
        if rig.scene["handling"].get("lidar_navigation"):
            from .handling_navigation import ObservedNavigation
            self.observed_navigation=ObservedNavigation(self)

    def waypoint(self,pose,target,**tolerance):
        gain = self.motion["position_gain_s_inv"]
        # Slow the last approach smoothly. The body can still coast after
        # the encoders have slowed, particularly near the return-zone edge.
        distance = math.dist(pose[:2], target[:2])
        near_gain = self.motion.get("arrival_gain_s_inv", 2.)
        if tolerance.get("position_tolerance", .005) < .001:
            # Use the original gentle braking law on the final docking leg.
            near_gain = 2.
        gain = min(gain, near_gain + distance / .12)
        speed = self.motion.get("travel_linear_m_s", self.motion["linear_m_s"])
        if self.motion.get("conservative_return") and self.state == "return_route":
            speed = self.motion["linear_m_s"]
            gain = min(gain, 2. + distance / .12)
        if self.state == "return_route" and tolerance.get("position_tolerance", .005) < .001:
            speed = self.motion.get("parking_linear_m_s", speed)
        return waypoint_command(pose,target,linear_limit=speed,
            yaw_limit=self.motion["yaw_rad_s"],gain=gain,**tolerance)

    def key(self,code):
        return code if self.batches==1 else str(self.batch)+':'+str(code)

    def event(self,state,**data):
        self.state=state;self.rig.trial='handling_'+state
        row={'time_s':self.rig.s.getTime(),'state':state,'batch':self.batch,**data}
        self.events.append(row)
        with (self.rig.run_dir/'handling_events.jsonl').open('a',encoding='utf-8') as f: f.write(json.dumps(row)+'\n')
        if getattr(self.rig, 'interactive_event', None): self.rig.interactive_event(row)

    def observe_floor(self, now, yaw):
        self.floor_history.append((now, [*self.odo.pose[:2], yaw], tuple(self.floor.encoder_xy)))
        if not self.state.endswith('_route') or now-self.floor_observation_s < .095:
            return
        self.floor_observation_s = now
        frame = self.arm.wrist_frame()
        if frame is None:
            self.floor.unavailable_frame()
            return
        capture, image, q = frame
        if abs(q['yaw']+math.pi/6) > .005 or q['reach'] > .001 or q['lift'] < .119:
            return
        for time_s, pose, encoder_xy in self.floor_history:
            if time_s != capture:
                continue
            fix = self.floor.observe(image, self.arm.camera.getFov(), q, pose,
                                     exposure_encoder_xy=encoder_xy)
            dx, dy = fix[0] - pose[0], fix[1] - pose[1]
            # Roll the observed offset forward through predictions made in transit.
            for later, estimate, _ in self.floor_history:
                if later >= capture:
                    estimate[0] += dx
                    estimate[1] += dy
            x, y, heading = self.odo.pose
            self.odo.pose = (x + dx, y + dy, heading)
            return
        self.floor.unavailable_frame()

    def tick(self):
        # Honor a pending stop before grasp synchronization can detach a payload.
        if getattr(self.rig, 'interactive_poll', None): self.rig.interactive_poll()
        self.adapter.sync()
        if self.odo is not None:self.scan_pose=tuple(self.odo.pose)
        self.rig.tick()
        self.arm.capture_wrist()
        if (self.station or self.rig.race_conditions is not None) and self.scan_pose is not None:
            # Webots sampled the chassis before this step's wheel delta was applied.
            truth_xy = self.rig.sampled_base_xy
            estimate_xy = self.scan_pose[:2]
            error = math.dist(estimate_xy, truth_xy)
            stats = self.odometry_error
            stats['samples'] += 1
            stats['max_position_error_m'] = max(stats['max_position_error_m'] or 0., error)
            stats['last_sample'] = {'time_s': self.rig.s.getTime(), 'state': self.state,
                                    'estimated_xy_m': estimate_xy, 'ground_truth_xy_m': truth_xy,
                                    'position_error_m': error}
        self.stm_link.tick(self.rig.s.getTime())
        if self.rig.blocked: raise HandlingFault('chassis_truth_guard')
        if self.odo is not None:
            heading = self.rig.imu.getRollPitchYaw()[2]
            if self.floor:
                self.observe_floor(self.rig.s.getTime(), heading)
            base = self.odo.pose
            angles = [s.getValue() for s in self.rig.sensors]
            if self.station and self.motion.get("reuse_parked_encoders"):
                self.station.track_still_wheels(self.rig.s.getTime(), angles, self.rig.last_command)
            if not self.odo.update(angles,heading,self.rig.s.getTime()):
                self.rig.command();raise HandlingFault(self.odo.fault)
            if self.floor:
                self.odo.pose = self.floor.predict(base, self.odo.pose)
            elif self.station:
                self.odo.pose = self.station.predict(base, self.odo.pose, heading)
        self.judge.sample(self.state,(len(self.adapter.transitions),len(self.adapter.codes)),self.adapter.codes,self.batch)

    def send_motion(self,command):
        now=self.rig.s.getTime()
        seq=self.pi_link.seq
        raw_frame=self.pi_link.motion(now,*command)
        frames=self.bridge_fault.apply_batch(raw_frame,seq)
        if not frames:
            self.bridge_records.append({'tx_time_s':now,'rx_time_s':now,'frame':raw_frame,
                'delivered':False,'seq':seq,'kind':'motion'})
            accepted=self.stm_link.tick(now)
            if accepted==(0.,0.,0.) and tuple(command)!=(0.,0.,0.):
                self.bridge_last_reason=self.stm_link.last_kind
                raise HandlingFault('bridge_motion_rejected:'+self.stm_link.last_kind)
            self.rig.command(*accepted);return
        for frame in frames:
            self.bridge_records.append({'tx_time_s':now,'rx_time_s':now,'frame':frame,
                'delivered':True,'seq':seq,'kind':'motion'})
            if not self.stm_link.receive(frame,now):
                self.bridge_last_reason=self.stm_link.last_kind
                raise HandlingFault('bridge_motion_rejected:'+self.stm_link.last_kind)
        accepted=self.stm_link.tick(now)
        if accepted!=tuple(command):
            raise HandlingFault('bridge_command_mismatch')
        self.rig.command(*accepted)

    def send_stop(self):
        now=self.rig.s.getTime()
        seq=self.pi_link.seq
        frame=self.pi_link.stop(now)
        self.bridge_records.append({'tx_time_s':now,'rx_time_s':now,'frame':frame,
            'delivered':True,'seq':seq,'kind':'stop'})
        if self.stm_link.receive(frame,now):self.rig.command()
        else:self.rig.command()

    def navigate(self,target,*,precise=False):
        self.arm.stow()
        q=self.arm.readings()
        if q['reach']>.001 or abs(q['yaw']+math.pi/6)>.003 or q['lift']<.11 or self.arm.latch.isLocked():
            raise HandlingFault('travel_interlock')
        tolerance={"position_tolerance":.0005,"yaw_tolerance":.001} if precise else {}
        if self.observed_navigation is not None:
            return self.observed_navigation.navigate(target,tolerance)
        if self.station:
            return self.station.navigate(target,tolerance)
        record={'start':self.odo.pose,'target':target,'arrived':False}
        self.routes.append(record)
        self.drive_leg(target,tolerance,record)

    def confirm_stopped_at(self, target, tolerance, stable_frames):
        self.send_stop()
        previous = [sensor.getValue() for sensor in self.rig.sensors]
        stable = 0
        for _ in range(64):
            self.tick()
            if not self.waypoint(self.odo.pose, target, **tolerance)[1]:
                return False
            angles = [sensor.getValue() for sensor in self.rig.sensors]
            still = all(abs(a - b) <= .001 for a, b in zip(angles, previous))
            stable = stable + 1 if still else 0
            if stable >= stable_frames:
                return True
            previous = angles
        raise HandlingFault("arrival_wheels_not_settled")

    def drive_leg(self,target,tolerance,record, *, continue_to=None):
        planner=Planner(self.rig.layout,self.rig.p,linear_limit=self.motion["linear_m_s"],yaw_limit=self.motion["yaw_rad_s"])
        plan=planner.plan(self.odo.pose,target)
        record['plan']=plan
        if plan['status']!='ok': raise HandlingFault('route_'+plan['status'])
        record['arrival_tolerances']=tolerance or {'position_tolerance':.005,'yaw_tolerance':.01}
        settle_frames = self.motion.get("settle_encoder_frames", 0)
        path=plan['path'][1:]
        if settle_frames and not path:
            path = [target]
        for index,goal in enumerate(path):
            for _ in range(1400):
                pose = self.odo.pose
                handoff = self.motion.get("transit_handoff_m", 0.)
                next_goal = path[index+1] if index+1 < len(path) else continue_to
                if (handoff and next_goal is not None and math.dist(pose[:2], goal[:2]) <= handoff
                        and abs(math.remainder(goal[2]-pose[2], math.tau)) <= .04
                        and planner.edge_allowed(pose, next_goal)):
                    if index+1 == len(path):
                        record.update(actual=tuple(pose), arrived=False, continued_to=next_goal,
                                      handoff_s=self.rig.s.getTime())
                        return
                    break
                command,arrived=self.waypoint(pose,goal,**tolerance)
                self.send_motion(command)
                if arrived:
                    if index < len(path) - 1:
                        break
                    if settle_frames:
                        if self.confirm_stopped_at(goal, tolerance, settle_frames):
                            break
                    else:
                        for _ in range(16): self.tick()
                        if self.waypoint(self.odo.pose,goal,**tolerance)[1]: break
                else: self.tick()
            else: raise HandlingFault('navigation_timeout')
        if not settle_frames:
            self.send_stop()
            for _ in range(16): self.tick()
        record['actual']=self.odo.pose
        record['arrived']=self.waypoint(self.odo.pose,target,**tolerance)[1]
        if not record['arrived']: raise HandlingFault('arrival_failed')

    def body_point(self,world_xy):
        # Rule-defined station centre transformed using estimated vehicle pose.
        x,y,yaw=self.odo.pose;dx,dy=world_xy[0]-x,world_xy[1]-y
        return math.cos(yaw)*dx+math.sin(yaw)*dy,-math.sin(yaw)*dx+math.cos(yaw)*dy

    def read_qr(self):
        previous=None
        for _ in range(48):
            self.tick();image=camera_bgr(self.arm.front);hit=decode_task(image, quarter_turn=self.motion.get('qr_quarter_turn', False))
            if hit and hit['text']==previous:
                cv2.imwrite(str(self.rig.run_dir/'images/task_qr.png'),image)
                self.event('task_confirmed',observation=hit)
                return hit
            previous=hit['text'] if hit else None
        cv2.imwrite(str(self.rig.run_dir/'images/task_qr_failed.png'),image)
        raise HandlingFault('qr_timeout')

    def select_slot(self,index, *, storing, next_xy=None):
        # At 300mm tool height the held block bottom is above the tray loads.
        # Keep that clearance, but avoid an unnecessary transport-yaw detour.
        if not self.arm.parallel_transfer or self.arm.readings()["lift"] < .092:
            self.arm.move(lift=.12)
        if self.arm.parallel_transfer:
            # Select one of two access points on the existing 52 mm slot
            # circle. Preserve slot identity while presenting its nearer side.
            q = self.arm.readings()
            if next_xy is not None and self.motion.get("tray_lookahead"):
                rates = {axis:self.arm.motors[axis].getMaxVelocity() for axis in ("yaw","tray","reach","lift")}
                xy, tray = retrieve_slot_pose(index, next_xy, q, self.arm.LIMITS, rates)
            else:
                near = math.copysign(math.radians(110.), q["yaw"])
                xy, tray = slot_pose(index, near, q["tray"], self.arm.LIMITS["tray"])
            if storing:
                self.arm.aim(*xy, .30, tray=tray)
            else:
                self.arm.view(*xy, tray=tray)
        else:
            xy = (-.092,0.)
            self.arm.move(tray=-index*2*math.pi/3)
        self.arm.region=(*xy,.035)
        return xy

    def store(self,code,index,label):
        xy = self.select_slot(index, storing=True)
        self.event('tray_store',code=code,slot=index)
        matching_payload = self.arm.payload_code == code
        observation = self.arm.put(*xy, .196)
        # put() ends in the slot's viewing pose with the released payload
        # visually stable. Apply the narrower slot ROI before using its frame.
        slot_x, slot_y, radius = self.arm.region
        reused = (self.arm.feedback_handoffs and matching_payload and
                  observation["received_s"] == self.rig.s.getTime() and
                  math.dist(observation["body_xy_m"], (slot_x, slot_y)) <= radius)
        if not reused:
            self.arm.view(*xy)
            observation = self.arm.locate(code, .196, label)
        self.adapter.retain_support()
        self.ledger[self.key(code)]='tray'
        self.event('tray_confirmed',code=code,slot=index,observation=observation,reused_release_frame=reused)

    def retrieve(self,code,index,label, *, next_xy):
        xy = self.select_slot(index, storing=False, next_xy=next_xy)
        self.arm.view(*xy)
        self.event('tray_retrieve',code=code,slot=index)
        self.arm.pick(code,.196,label)
        self.ledger[self.key(code)]='gripper'

    def batch_confirm(self,state,order):
        if {c+6*(self.batch-1) for c in order}!=self.adapter.carried or any(self.ledger.get(self.key(c))!='tray' for c in order):
            raise HandlingFault('batch_inventory_mismatch')
        self.event(state,codes=list(order),slots={str(c):i for i,c in enumerate(order)})

    def go_to_raw(self):
        # The turntable lies in +Y. Backing away increases its clearance.
        raw_y = .96 - self.motion.get("raw_dock_setback_m", 0.)
        self.event('raw_route');self.navigate((0.,raw_y,math.pi/2))

    def load_raw(self,index,code):
        r=self.rig
        self.arm.region=(*self.body_point(r.layout.raw_material_center),r.layout.raw_material_disc_radius+.01)
        self.arm.aim(.30,0.,.30)
        self.event('raw_pick',code=code)
        if r.scene['handling'].get('raw_turntable'):
            for attempt in range(6):
                self.arm.view_turntable()
                window=self.arm.wait_raw_window(code,same_carrier=index>0 and attempt==0)
                self.event('raw_window_acquired',code=code,attempt=attempt,window=window[1])
                try:
                    proof=self.arm.pick(code,.15,f'raw_{code}_attempt{attempt}',raw_window=window)
                    break
                except RawWindowMissed as exc:
                    self.arm.raw_deadline=None
                    if self.arm.latch.isLocked():raise HandlingFault('raw_retry_payload_state_ambiguous')
                    self.arm.latch.unlock();self.arm.move(grip=0.);self.arm.stow()
                    self.event('raw_window_retry',code=code,attempt=attempt,reason=str(exc))
            else:raise HandlingFault('raw_window_retries_exhausted')
        else:
            proof=self.arm.pick(code,.15,f'raw_{code}',allow_reobserve=True)
        self.ledger[self.key(code)]='gripper'
        self.event('grasp_confirmed',code=code,observations=proof)
        self.store(code,index,f'tray_{code}')

    def go_to_roughing(self):
        self.event('roughing_route')
        self.navigate((0., -.87, self.motion.get("rough_work_yaw_rad", -math.pi/2)))

    def place_roughing(self,index,code,ring):
        xy=self.rig.layout.roughing_placements[ring-1]
        self.retrieve(code,index,f'tray_pick_{code}',next_xy=self.body_point(xy))
        self.event('roughing_place',code=code,target=xy)
        self.arm.put(*self.body_point(xy),.06)
        score=self.judge.placed(code+6*(self.batch-1),(*xy,.03))
        if not score['ok']:raise HandlingFault('roughing_placement_failed')
        self.ledger[self.key(code)]='roughing';self.event('roughing_confirmed',code=code,ring=ring,score=score)

    def recover_roughing(self,index,code,ring):
        xy=self.rig.layout.roughing_placements[ring-1]
        point=self.body_point(xy)
        self.arm.region=(*point,.045);self.arm.view(*point)
        self.event('roughing_retrieve',code=code)
        self.arm.pick(code,.06,f'roughing_pick_{code}')
        self.ledger[self.key(code)]='gripper'
        self.store(code,index,f'tray_return_{code}')

    def go_to_staging(self):
        self.event('staging_route')
        self.navigate((-.87, 0., self.motion.get("staging_work_yaw_rad", math.pi)))

    def place_staging(self,index,code,ring):
        xy=self.rig.layout.staging_placements[ring-1]
        target=self.body_point(xy)
        if self.batch==2:
            # Observe the actual lower item while the gripper is empty.
            # Never reuse an ideal first-layer coordinate as stack aim.
            self.arm.region=(*target,.045);self.arm.view(*target)
            require_cap = self.motion.get("locate_lower_cap", False)
            lower=self.arm.locate(code,.06,f'lower_stack_{code}',require_cap=require_cap,allow_reobserve=require_cap)
            target=lower['body_xy_m']
            self.event('stack_lower_observed',code=code,ring=ring,observation=lower)
        self.retrieve(code,index,f'staging_tray_pick_{code}',next_xy=target)
        self.event('staging_place',code=code,target=xy)
        self.arm.put(*target, .06*self.batch, stacked=self.batch==2,
                     cap_fallback=self.batch==1 and self.motion.get("first_layer_cap_fallback", False))
        score=self.judge.placed(code+6*(self.batch-1),(*xy,.03+.06*(self.batch-1)))
        self.placements.append({'code':code,'batch':self.batch,'ring':ring,**score})
        if not score['ok']:raise HandlingFault('staging_placement_failed')
        if self.batch==2:
            stack=self.judge.stacked(code,xy);self.stack_scores.append({'code':code,'ring':ring,**stack})
            if not stack['ok']: raise HandlingFault('stack_alignment_or_stability_failed')
            self.event('stack_confirmed',code=code,score=stack)
        self.ledger[self.key(code)]='staging';self.event('staging_confirmed',code=code,ring=ring,score=score)

    def run(self):
        r=self.rig
        try:
            self.event("init")
            # One explicit vehicle setup reset. Material handling is confined
            # to the declared environment/grasp adapters, never controller aim.
            self.arm.move(lift=-.04,yaw=-math.pi/6)
            start=(1.04,1.04,math.pi if self.station else 0.)
            r.reset(start,'handling_start')
            self.odo=Odometry(r.p,start,[s.getValue() for s in r.sensors],r.s.getTime())
            if self.station:
                self.event("station_launch")
                self.station.fix("launch")
            self.event('read_code_route');self.navigate((.88,0.,0.))
            self.event('read_code')
            while True:
                try:
                    task=self.read_qr()
                    self.recovery.complete('task_qr')
                    break
                except HandlingFault as exc:
                    decision=self.recovery.on_fault(str(exc),payload_locked=bool(self.adapter.carried))
                    self.event('recovery_decision',decision=decision)
                    if decision['action']!='retry_qr':
                        self.failed_state = 'read_code'
                        raise
                    self.send_stop()
                    for _ in range(8): self.tick()
            if self.batches==2 and task['format']!='competition-four-group':
                raise HandlingFault('two_batches_require_official_task')
            def prepare_next_batch(parsed_task, batch_index):
                if any(v!='staging' for v in self.ledger.values()):
                    raise HandlingFault('first_batch_not_stored')
                ids=self.adapter.replenish()
                self.event('fixture_replenished',new_item_ids=ids,
                           scope='explicit assistant-referee loading; no existing item moved')
                for _ in range(32):self.tick()

            def on_batch_start(parsed_task, batch_index, order, roughing, staging):
                self.batch=batch_index+1
                self.arm.image_prefix=f'b{self.batch}_'
                self.event('batch_started',order=order,roughing_slots=roughing,
                           staging_slots=staging)

            perform_task(self, task, batch_count=self.batches, item_limit=self.items,
                         prepare_next_batch=prepare_next_batch,
                         on_batch_start=on_batch_start)
            self.event('return_route')
            parking_yaw = self.motion.get("parking_yaw_rad", start[2])
            parking_y = self.motion.get("garage_target_y_m", 1.043)
            self.navigate((1.043, parking_y, parking_yaw), precise=True)
            parked=r.layout.check_robot_pose(*self.odo.pose,length=r.p['length_m'],width=r.p['width_m'],start_zone_policy='require_contained')
            if not parked['allowed'] or 'start_top' not in parked['start_zone_contained_in']:
                raise HandlingFault('parking_envelope_not_contained')
            self.arm.move(lift=-.04)
            self.event('complete')
        except HandlingCancelled as exc:
            self.failed_state = self.state
            self.failure=str(exc);self.send_stop();self.arm.stop()
            self.event('stopped',reason=self.failure)
        except Exception as exc:
            self.failed_state = self.failed_state or self.state
            self.failure=str(exc);self.send_stop();self.arm.stop()
            decision=self.recovery.on_fault(self.failure,
                payload_locked=bool(self.adapter.carried))
            self.event('recovery_decision',decision=decision)
            self.event('fault',reason=self.failure)
            for _ in range(16):
                try: r.tick()
                except Exception: break
        finally:
            self.send_stop()
            write_log(r.run_dir/'bridge_frames.jsonl',self.bridge_records)
            (r.run_dir/'handling_judge.json').write_text(json.dumps(self.judge.rows),encoding='utf-8')
        timing=summarize_timing(self.events,r.s.getTime())
        result={'name':'handling_episode','ok':self.state=='complete','failure':self.failure,
                'items_requested':self.items,'setup_resets':1,'ledger':self.ledger,'routes':self.routes,
                'placements':self.placements,'events':self.events,'guard_hits':len(r.blocked),'transport':'batch',
                'odometry_updates':self.odo.updates if self.odo else 0,
                'grasp_transitions':self.adapter.transitions,
                'arm_geometry':{'summary':workspace_summary(),'checks':self.arm.geometry_checks},
                'batches_requested':self.batches,'stack_scores':self.stack_scores,
                'bridge':{'accepted':self.stm_link.stats.accepted,'dropped':self.stm_link.stats.dropped,
                    'stale':self.stm_link.stats.stale,'duplicate':self.stm_link.stats.duplicate,
                    'crc_errors':self.stm_link.stats.crc_errors,'watchdog_s':self.stm_link.watchdog_s,
                    'fault_injection':self.bridge_fault.config(),'last_reason':self.bridge_last_reason,
                    'capture_path':'bridge_frames.jsonl','capture_records':len(self.bridge_records)},
                'recovery':self.recovery.snapshot(),
                'timing':timing,
                'motion_profile':self.motion,
                'arm_moves':self.arm.moves,
                'actuator_routing':r.actuators.snapshot(),
                'release_settling':self.arm.settling_observations,
                'lidar_navigation':self.observed_navigation.result() if self.observed_navigation else {"enabled":False},
                'scope':'three-slot batch transport; six-colour selection; optional two-batch same-colour stacking and explicit fixture replenishment; '+
                    ('rotating ideal raw carrier with image-learned stop windows and bounded blind final descent; ' if r.scene['handling'].get('raw_turntable') else 'stationary raw fixture; ')+
                    'ideal rigid grasp and tray retention; '+("rule geometry plus lidar-observed static obstacles; strict coverage; " if self.observed_navigation else "known-map ideal navigation; ")+'not full competition'}
        if self.floor:
            result['floor_localization'] = {'source': 'wrist camera, joint angles, IMU and known painted rectangles',
                                            'frames': self.floor.frames, 'axis_updates': self.floor.axis_updates,
                                            'wheel_distance_scale': self.floor.distance_scale}
            result['scope'] = result['scope'].replace('known-map ideal navigation', 'known-map camera/encoder/IMU navigation')
        if self.station:
            result['station_lidar'] = {'enabled':True, 'stops':self.station.stops,
                                       'policy':self.station.policy, 'reference':self.station.landmarks,'moving_feedback':'wheel_encoders_and_imu'}
            result['scope'] = result['scope'].replace('known-map ideal navigation','known-map odometry with parked lidar fixes')
            result['odometry_error'] = self.odometry_error
            result['failed_state'] = self.failed_state
        if r.race_conditions is not None:
            result['race_conditions'] = r.race_conditions
            if self.arm.wrist_transport:
                result['wrist_transport'] = self.arm.wrist_transport.report()
            result['odometry_error'] = self.odometry_error
            if r.ground.drive:
                result['ground_response'] = r.ground.report()
            result['failed_state'] = self.failed_state
            if not self.observed_navigation:
                result['scope'] = result['scope'].replace('known-map ideal navigation', 'known-map encoder/IMU navigation')
        result['referee']=referee_evaluate(result,time_limit_s=self.referee_time_limit_s)
        (r.run_dir/'handling_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        return result


def run_handling(rig,items=1,bridge_fault=None,referee_time_limit_s=None):
    if items not in (1,2,3): raise ValueError('items must be 1..3')
    return Episode(rig,items,bridge_fault=bridge_fault,referee_time_limit_s=referee_time_limit_s).run()
