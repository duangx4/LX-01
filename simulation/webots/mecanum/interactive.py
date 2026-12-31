"""Single-threaded Robot Window session; task cancellation is polled each step.

Each start restores an explicit simulator fixture snapshot. This is a new
experiment, never a resume or a vehicle/material teleport within a task.
"""
from __future__ import annotations
import base64
import csv
import copy
import json
import os
from pathlib import Path
import shutil
import time

MAPPING={'W':(.12,0.,0.),'S':(-.12,0.,0.),'A':(0.,.12,0.),
         'D':(0.,-.12,0.),'Q':(0.,0.,.5),'E':(0.,0.,-.5)}


def prepare_attempt(parent,folder,meta,attempt):
    """Snapshot the launched fixture before work; never backfill old runs."""
    for name in ('mecanum/scene.json','worlds/car_mecanum.wbt',
                 'controllers/mecanum_supervisor/mecanum_supervisor.py'):
        destination=folder/name
        destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(parent/name,destination)
    manifest=copy.deepcopy(meta)
    manifest.update(schema='mecanum_gui_attempt/v1',job_id=f"{meta['job_id']}/attempt-{attempt:03d}",
                    parent_job_id=meta['job_id'],run_dir=str(folder),status='running',
                    attempt=attempt,started_unix=time.time(),fixture_reset=True)
    manifest.pop('result',None)
    (folder/'run_meta.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return manifest


def finish_attempt(folder,manifest,rig,outcome,state,failure):
    """Record actual geometry and terminal state, including constructor faults."""
    if rig and getattr(rig, 'actuators', None): rig.actuators.snapshot()
    geometry=rig.geometry() if rig else {'ok':False,'error':'rig initialization failed'}
    attachments=({'checks':rig.attachment_checks,'max_center_error_m':rig.max_wheel_center_error_m,
                  'max_axle_error':rig.max_axle_error,'failure':rig.attachment_failure,
                  'ok':rig.attachment_failure is None and rig.attachment_checks==4*rig.step_count and rig.step_count>0}
                 if rig else {'checks':0,'failure':'rig initialization failed','ok':False})
    result={'schema':'car_mecanum_result/v1','job_id':manifest['job_id'],
            'status':'ok' if state=='succeeded' else 'failed','state':state,'failure':failure,
            'geometry':geometry,'wheel_attachments':attachments,'trials':[outcome] if outcome else [],
            'simulation_time_s':rig.s.getTime() if rig else 0.,'started_unix':manifest['started_unix'],
            'finished_unix':time.time(),'steps':rig.step_count if rig else 0}
    manifest.update(status=state,result=result,finished_unix=result['finished_unix'])
    for name,data in (('result.json',result),('run_meta.json',manifest)):
        (folder/name).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return manifest


class Fixture:
    def __init__(self,s,scene):
        self.s,self.scene=s,scene
        self.blocks=[]
        for item_id in range(1,13):
            node=s.getFromDef(f'TASK_BLOCK_{item_id}')
            if node:
                parent=node.getParentNode()
                self.blocks.append((parent.getField('children'),node.exportString()))
        self.start_pose=tuple(scene['robot']['gui_start_pose'])

    def restore(self):
        # Preserve the Robot, controller, devices, base and carrier nodes.
        # Only blocks may have been reparented by the grasp adapter.
        for i in range(1,13):
            node=self.s.getFromDef(f'TASK_BLOCK_{i}')
            if node:node.remove()
        for parent,source in self.blocks:parent.importMFNodeFromString(-1,source)
        base=self.s.getFromDef('MECANUM_BASE')
        base.getField('translation').setSFVec3f([self.start_pose[0],self.start_pose[1],0.])
        base.getField('rotation').setSFRotation([0.,0.,1.,self.start_pose[2]])
        base.resetPhysics()
        carrier=self.s.getFromDef('TURNTABLE')
        settings=self.scene.get('handling',{}).get('raw_turntable')
        angle=0.
        if settings:
            from .raw_turntable import TurntableMotion
            angle=TurntableMotion(**settings).angle(0.)
        carrier.getField('rotation').setSFRotation([0.,0.,1.,angle])
        for name in ('yaw','lift','reach','grip','tray'):
            device=self.s.getDevice('tray_yaw' if name=='tray' else 'arm_'+name)
            device.setVelocity(device.getMaxVelocity())
            device.setPosition(0.)
        self.s.simulationResetPhysics()


class Session:
    def __init__(self,s,scene,folder,rig_type,rig):
        self.s,self.scene,self.folder,self.rig_type,self.rig=s,scene,Path(folder),rig_type,rig
        self.fixture=Fixture(s,scene) if scene.get('handling') else None
        self.keyboard=s.getKeyboard();self.keyboard.enable(32)
        self.mode='manual';self.state='idle';self.phase='idle';self.batch=0
        self.active=(0.,0.,0.);self.expiry=0.;self.inputs=0
        self.pending=False;self.cancel=False;self.running=False;self.episode=None
        self.attempt=0;self.last_result=None;self.notice='';self.last_publish=-1.
        self.qr_observation=None
        self.run_meta=json.loads((self.folder/'run_meta.json').read_text(encoding='utf-8'))
        self.rig.interactive_poll=self.poll
        self.publish(force=True)

    def log(self,**data):
        with (self.folder/'interactive_events.jsonl').open('a',encoding='utf-8') as f:
            f.write(json.dumps({'time_s':self.s.getTime(),'attempt':self.attempt,**data},ensure_ascii=False)+'\n')

    def receive(self,message,source='panel'):
        self.inputs+=1
        self.log(source=source,message=message,running=self.running)
        if message in ('STOP',' '):
            self.active=(0.,0.,0.);self.expiry=0.;self.pending=False
            if self.running:self.cancel=True
            else:
                self.rig.command();self.notice='已停车'
        elif message in ('MODE:manual','MODE:auto'):
            wanted=message.split(':')[1]
            if wanted=='auto' and not self.fixture:
                self.notice='当前场景没有搬运机构，请使用 --gui 启动';return
            self.active=(0.,0.,0.);self.expiry=0.;self.pending=False
            self.rig.command()
            if self.running:self.cancel=True
            self.mode=wanted
        elif message=='START':
            if self.running:self.notice='任务正在运行，重复开始已忽略'
            elif self.mode!='auto':self.notice='请先选择自动搬运'
            elif self.fixture:self.pending=True
        elif message in MAPPING:
            if self.mode=='manual' and not self.running:
                self.active=MAPPING[message]
                self.expiry=self.s.getTime()+(.16 if source=='keyboard' else .5)
            else:self.notice='自动搬运期间不接受点动，请先停止并切换手动'

    def poll(self):
        message=self.s.wwiReceiveText()
        while message is not None:
            self.receive(message);message=self.s.wwiReceiveText()
        key=self.keyboard.getKey()
        while key!=-1:
            code=key & self.keyboard.KEY
            if code in (32,87,83,65,68,81,69):self.receive(chr(code),'keyboard')
            key=self.keyboard.getKey()
        self.publish()
        if self.running and self.cancel:
            from .handling import HandlingCancelled
            self.rig.command()
            if self.episode:self.episode.arm.stop()
            raise HandlingCancelled('user_stop')

    def event(self,row):
        if row['state']=='task_confirmed':
            # Only expose the image decoded by Episode, never fixture task truth.
            image=self.rig.run_dir/'images/task_qr.png'
            try:
                preview='data:image/png;base64,'+base64.b64encode(image.read_bytes()).decode('ascii')
            except OSError:
                preview=None  # Display failures must not abort a handling task.
            self.qr_observation={'text':row['observation']['text'],
                'format':row['observation']['format'],'time_s':row['time_s'],
                'image_path':image.as_posix(),
                'image_data_url':preview}
        self.phase=row['state'];self.batch=row['batch'];self.publish(force=True)

    def publish(self,force=False):
        now=self.s.getTime()
        if not force and now-self.last_publish<.256:return
        self.last_publish=now
        last_result={**self.last_result,'output_dir':Path(self.last_result['output_dir']).as_posix()} if self.last_result else None
        status={'schema':'mecanum_gui/v1','sim_time_s':now,'pose':self.rig.pose,
                'command':self.rig.last_command,'input_count':self.inputs,
                'guard_hits':len(self.rig.blocked),'mode':self.mode,'state':self.state,
                'phase':self.phase,'batch':self.batch,'attempt':self.attempt,
                'running':self.running,'handling_available':bool(self.fixture),
                'last_result':last_result,'notice':self.notice,'qr_observation':self.qr_observation}
        (self.folder/'interactive_status.json').write_text(json.dumps(status,ensure_ascii=False,indent=2),encoding='utf-8')
        self.s.wwiSendText(json.dumps(status,ensure_ascii=False))

    def start(self):
        from .handling import Episode
        self.pending=False;self.cancel=False;self.active=(0.,0.,0.);self.expiry=0.
        self.rig.command();self.rig.interactive_poll=None
        self.attempt+=1
        folder=self.folder/f'attempt-{self.attempt:03d}';folder.mkdir()
        manifest=prepare_attempt(self.folder,folder,self.run_meta,self.attempt)
        attempt_rig=None
        self.running=True;self.state='running';self.phase='initializing';self.notice=''
        self.last_result=None;self.qr_observation=None;self.publish(force=True)
        self.log(action='task_start',fixture_reset=True,output=str(folder))
        outcome=None
        try:
            self.fixture.restore()
            attempt_rig=self.rig_type(self.s,self.scene,folder)
            self.rig=attempt_rig
            self.rig.bounded=True
            self.rig.interactive_poll=self.poll;self.rig.interactive_event=self.event
            limit=os.environ.get('MECANUM_REFEREE_TIME_LIMIT')
            self.episode=Episode(self.rig,int(os.environ.get('MECANUM_ITEMS','1')),
                                 referee_time_limit_s=float(limit) if limit else None)
            outcome=self.episode.run()
            success=outcome["ok"] and outcome["referee"]["passed"]
            self.state='succeeded' if success else ('stopped' if outcome['failure']=='user_stop' else 'failed')
            if outcome["ok"] and not success:outcome["failure"]="referee_time_limit"
            self.last_result={'ok':outcome['ok'],'failure':outcome['failure'],
                              'referee_passed':outcome['referee']['passed'],
                              'output_dir':str(folder)}
        except Exception as exc:
            self.state='failed';self.last_result={'ok':False,'failure':str(exc),'output_dir':str(folder)}
        finally:
            if attempt_rig:self.rig.command()
            if self.episode:self.episode.arm.stop()
            self.running=False;self.cancel=False;self.pending=False;self.episode=None
            self.rig.bounded=False;self.phase=self.state
            with (folder/'trajectory.csv').open('w',encoding='utf-8',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(['step','time_s','trial','cmd_vx','cmd_vy','cmd_wz',
                    *[f'cmd_{n}_rad_s' for n in ('fl','fr','rl','rr')],
                    *[f'measured_{n}_rad_s' for n in ('fl','fr','rl','rr')],'x_m','y_m','yaw_rad','violations'])
                if attempt_rig:writer.writerows(self.rig.rows)
            episode_result=outcome
            audit_meta=finish_attempt(folder,manifest,attempt_rig,episode_result,self.state,
                                      self.last_result.get('failure') if self.last_result else 'missing_result')
            attempt_result=audit_meta['result']
            if self.attempt==1:
                root_result={**attempt_result,'job_id':self.run_meta['job_id'],'attempts':[str(folder)]}
            else:
                root_result=json.loads((self.folder/'result.json').read_text(encoding='utf-8'))
                prior_trials=root_result.get('trials',[])
                prior_attempts=root_result.get('attempts',[])
                root_result={**attempt_result,'job_id':self.run_meta['job_id'],
                             'trials':prior_trials+([episode_result] if episode_result else []),
                             'attempts':prior_attempts+[str(folder)]}
            (self.folder/'result.json').write_text(json.dumps(root_result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
            self.log(action='task_finished',state=self.state,result=self.last_result,
                     command=self.rig.last_command,guard_hits=len(self.rig.blocked))
            self.publish(force=True)
            self.rig.interactive_poll=self.poll

    def run(self):
        while True:
            self.poll()
            if self.pending:self.start()
            self.rig.command(*(self.active if self.mode=='manual' and self.s.getTime()<self.expiry else (0.,0.,0.)))
            self.rig.tick()
            if len(self.rig.rows)>1000:del self.rig.rows[:500]
