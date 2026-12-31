"""Replay raw handling lidar evidence independently of navigation decisions."""
import base64
import json
import math
from .perception import ScanMap,decode_scan
from .coverage import Coverage
from .bridge import decode
from .lidar_model import sensor_specs, scan_options, coverage_options
from ..arena.layout import build_layout


def audit_navigation(folder,result,scene,judge):
    evidence=result.get("lidar_navigation",{})
    if not evidence.get("enabled"):
        return {},{}
    layout=build_layout(scene["arena"],obstacle_count=0)
    memory=ScanMap(field_half=layout.half,known_discs=[(*layout.raw_material_center,layout.raw_material_disc_radius)],known_rects=[r.bounds for r in layout.station_zones+layout.forbidden_blocks])
    specs={s['name']:s for s in sensor_specs(scene)}
    scans=[json.loads(line) for line in (folder/"handling_lidar_scans.jsonl").read_text().splitlines()]
    truth={round(row["time_s"],7):row for row in judge}
    motions={}
    for line in (folder/"bridge_frames.jsonl").read_text().splitlines():
        row=json.loads(line)
        if row["kind"]=="motion" and row["delivered"]:
            command=decode(base64.b64decode(row["frame_b64"]))["payload"]
            motions[round(row["tx_time_s"],7)]=tuple(command[k] for k in ("vx","vy","wz"))
    index=0;route=None;coverage=Coverage();valid=True;permit_ok=True;pose_ok=True
    accepted=0;max_pose_error=0.;replayed=0
    def consume(row):
        nonlocal coverage,route,valid,pose_ok,max_pose_error,replayed
        if route!=row["route"]:coverage=Coverage();route=row["route"]
        now=row["time_s"];pose=row["pose"]
        frame=truth.get(round(now,7))
        if frame is None:pose_ok=False
        else:
            err=math.dist(pose[:2],frame["base_position"][:2])
            yaw=math.atan2(frame["base_orientation"][3],frame["base_orientation"][0])
            da=abs(math.atan2(math.sin(pose[2]-yaw),math.cos(pose[2]-yaw)))
            max_pose_error=max(max_pose_error,err)
            pose_ok=pose_ok and err<.001 and da<.001 and row["pose_source"]=="encoder_imu"
        valid=valid and len(row["scans"])==len(specs) and {s['name'] for s in row['scans']}==set(specs)
        for number,scan in enumerate(row["scans"]):
            ranges=[math.inf if v=="inf" else v for v in scan["ranges"]]
            points=[(math.inf,)*3 if p is None else tuple(p) for p in scan["points"]]
            spec=specs[scan['name']]
            points=decode_scan(points,ranges,**scan_options(spec))
            valid=valid and scan['translation_m']==spec['translation_m'] and scan['yaw_rad']==spec.get('yaw_rad',0.) and scan['field_of_view_rad']==spec.get('field_of_view_rad',2*math.pi)
            offset=tuple(scan["translation_m"][:2])
            valid=valid and .02<=scan["translation_m"][2]<=.1
            valid=memory.ingest(points,pose,now,scene["robot"]["params"],offset=offset,allow_same_timestamp=number>0,sensor_yaw=scan["yaw_rad"]) and valid
            valid=coverage.observe(ranges,pose,now,offset=offset,allow_same_timestamp=number>0,sensor_yaw=scan["yaw_rad"],field_of_view=scan["field_of_view_rad"],**coverage_options(spec)) and valid
        expected=[[o.x,o.y,o.radius_m] for o in memory.obstacles()]
        valid=valid and expected==row["obstacles"]
        replayed+=1
    for decision in evidence["decisions"]:
        now=decision["time_s"]
        while index<len(scans) and scans[index]["time_s"]<=now+1e-9:
            consume(scans[index]);index+=1
        if decision["accepted"] is not None:
            command=tuple(decision["accepted"])
            permit=coverage.permits(decision["pose"],command,now,scene["robot"]["params"])
            permit_ok=permit_ok and permit["allowed"] and memory.healthy(now) and motions.get(round(now,7))==command
            accepted+=1
    while index<len(scans):consume(scans[index]);index+=1
    checks={"lidar_raw_frames_replay":valid and replayed>0,
        "lidar_poses_match_independent_judge":pose_ok,
        "lidar_every_accepted_command_has_fresh_coverage":permit_ok and accepted>0,
        "lidar_all_routes_use_observed_map":len(result["routes"])==8 and all(r.get("strict_coverage") and r.get("navigation")=="observed_static_obstacles" for r in result["routes"])}
    return checks,{"replayed_scan_times":replayed,"accepted_commands":accepted,"max_scan_pose_error_m":max_pose_error,"observed_obstacles":[[o.x,o.y,o.radius_m] for o in memory.obstacles()]}
