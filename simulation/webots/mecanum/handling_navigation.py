"""Observed static-obstacle navigation for the handling episode.

Consumes actual simulated lidar frames and encoder/IMU estimates only. The
Supervisor collision guard remains an independent failure detector.
"""
from __future__ import annotations
import json
import math
from .coverage import Coverage
from .perception import ScanMap,decode_scan
from .planner import Planner
from .lidar_model import sensor_specs, simulated_scan, scan_options, coverage_options, due
from ..arena.layout import build_layout


class NavigationFault(RuntimeError):
    pass


class ObservedNavigation:
    def __init__(self,episode):
        self.e=episode;self.r=episode.rig
        self.layout=build_layout(self.r.scene["arena"],obstacle_count=0)
        self.memory=ScanMap(field_half=self.layout.half,known_discs=[(*self.layout.raw_material_center,self.layout.raw_material_disc_radius)],known_rects=[r.bounds for r in self.layout.station_zones+self.layout.forbidden_blocks])
        self.coverage=Coverage()
        self.last_time=None;self.replans=0;self.decisions=[]
        self.sensors=[]
        specs=sensor_specs(self.r.scene)
        for spec in specs:
            if not .02<=spec["translation_m"][2]<=.1:
                raise NavigationFault("lidar_plane_misses_low_obstacles")
            sensor=self.r.s.getDevice(spec["name"])
            sensor.enable(32);sensor.enablePointCloud()
            self.sensors.append((sensor,spec))

    def sample(self):
        now=self.r.s.getTime()
        if not due(now,self.last_time,self.r.scene['navigation_lidar']):return
        scans=[]
        for index,(sensor,spec) in enumerate(self.sensors):
            raw,ranges=simulated_scan(sensor,spec)
            points=decode_scan(raw,ranges,**scan_options(spec))
            offset=tuple(spec["translation_m"][:2])
            yaw=spec.get("yaw_rad",0.);fov=spec.get("field_of_view_rad",2*math.pi)
            if not self.memory.ingest(points,self.e.scan_pose,now,self.r.p,offset=offset,allow_same_timestamp=index>0,sensor_yaw=yaw):
                raise NavigationFault("lidar_map:"+str(self.memory.fault))
            if not self.coverage.observe(ranges,self.e.scan_pose,now,offset=offset,allow_same_timestamp=index>0,sensor_yaw=yaw,field_of_view=fov,**coverage_options(spec)):
                raise NavigationFault("lidar_coverage:"+str(self.coverage.fault))
            scans.append({"name":spec["name"],"translation_m":spec["translation_m"],
                "yaw_rad":yaw,"field_of_view_rad":fov,
                "ranges":[v if math.isfinite(v) else "inf" for v in ranges],
                "points":[list(v) if all(math.isfinite(x) for x in v) else None for v in points]})
        self.layout.obstacles=self.memory.obstacles()
        self.last_time=now
        with (self.r.run_dir/"handling_lidar_scans.jsonl").open("a",encoding="utf-8") as f:
            f.write(json.dumps({"time_s":now,"pose":self.e.scan_pose,"pose_source":"encoder_imu",
                "state":self.e.state,"route":self.route_id,"scans":scans,"obstacles":[[o.x,o.y,o.radius_m] for o in self.layout.obstacles]})+chr(10))

    def planner(self,clearance=.01):
        return Planner(self.layout,self.r.p,clearance=clearance,
            linear_limit=self.e.motion["linear_m_s"],yaw_limit=self.e.motion["yaw_rad_s"])

    def navigate(self,target,tolerance):
        e=self.e
        self.route_id=len(e.routes)+1
        self.coverage=Coverage();self.last_time=None
        e.send_stop()
        for _ in range(4):e.tick()
        self.sample()
        plan=self.planner().plan(e.odo.pose,target)
        record={"start":e.odo.pose,"target":target,"plan":plan,"arrived":False,
            "navigation":"observed_static_obstacles","strict_coverage":True,
            "arrival_tolerances":tolerance or {"position_tolerance":.005,"yaw_tolerance":.01},
            "plans":[plan],"replans":0,"scan_frames_start":self.memory.frames}
        e.routes.append(record)
        if plan["status"]!="ok":raise NavigationFault("observed_route_"+plan["status"])
        path=plan["path"][1:];index=0;waiting=0
        for step in range(9000):
            if self.r.scene['navigation_lidar'].get('model')=='stl19p':
                self.sample()
            if step%4==0:
                self.sample()
                check=self.planner(clearance=.005)
                remaining=[e.odo.pose]+path[index:]
                if any(not check.edge_allowed(a,b) for a,b in zip(remaining,remaining[1:])):
                    e.send_stop()
                    for _ in range(8):e.tick()
                    self.sample()
                    plan=self.planner().plan(e.odo.pose,target)
                    record["plans"].append(plan);record["replans"]+=1;self.replans+=1
                    record.setdefault("replan_events",[]).append({"time_s":self.r.s.getTime(),"reason":"observed_path_blocked","status":plan["status"]})
                    if plan["status"]!="ok" or record["replans"]>12:
                        raise NavigationFault("lidar_replan_"+plan["status"])
                    path=plan["path"][1:];index=0
            if not self.memory.healthy(self.r.s.getTime()):
                raise NavigationFault("lidar_stale_scan")
            goal=path[index] if path else target
            command,arrived=e.waypoint(e.odo.pose,goal,**tolerance)
            if arrived:
                if index+1<len(path):index+=1;continue
                e.send_stop()
                for _ in range(16):e.tick()
                self.sample()
                if e.waypoint(e.odo.pose,target,**tolerance)[1]:break
                continue
            now=self.r.s.getTime();allowed=None
            for factor in (1.,.5,.25,.125):
                candidate=tuple(v*factor for v in command)
                permit=self.coverage.permits(e.odo.pose,candidate,now,self.r.p)
                if permit["allowed"]:
                    allowed=candidate;break
            self.decisions.append({"time_s":now,"pose":e.odo.pose,"requested":command,
                "accepted":allowed,"coverage":permit,"scan_age_s":now-self.memory.last_time})
            if allowed is None:
                e.send_stop();waiting+=1;e.tick();self.sample()
                if waiting>8:raise NavigationFault("lidar_coverage_stop:"+str(permit))
            else:
                waiting=0;e.send_motion(allowed);e.tick()
        else:raise NavigationFault("lidar_navigation_timeout")
        e.send_stop()
        record.update(actual=e.odo.pose,arrived=e.waypoint(e.odo.pose,target,**tolerance)[1],
                      scan_frames_end=self.memory.frames)
        if not record["arrived"]:raise NavigationFault("lidar_arrival_failed")

    def result(self):
        return {"enabled":True,"strict_coverage":True,"scan_frames":self.memory.frames,
            "replans":self.replans,"obstacles":[[o.x,o.y,o.radius_m] for o in self.memory.obstacles()],
            "decision_count":len(self.decisions),"decisions":self.decisions,
            "map_source":"rule geometry plus lidar; no scene obstacle coordinates",
            "sensor_count":len(self.sensors),"sensor_model":self.r.scene["navigation_lidar"].get("model","generic"),
            "scope":"configured low-plane ideal snapshots; static obstacles; no SLAM or hardware calibration" }
