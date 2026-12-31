"""Process-boundary contract used by the Webots Pi-to-F405 simulation.

The production transport is intentionally not chosen here: this codec can be
carried over UART, CAN or a local socket. Raspberry Pi owns perception and
planning; STM32 owns actuation acceptance and the watchdog. No node truth is
available to either endpoint.
"""
from __future__ import annotations
import json
import math
import zlib
from dataclasses import dataclass


class BridgeFault(RuntimeError):
    pass


def _finite(values):
    return all(isinstance(v,(int,float)) and math.isfinite(v) for v in values)


def encode(kind,seq,time_s,payload):
    if not isinstance(kind,str) or not kind or not isinstance(seq,int) or seq<0 or not math.isfinite(time_s):
        raise ValueError('invalid bridge header')
    body={'v':1,'kind':kind,'seq':seq,'time_s':float(time_s),'payload':payload}
    raw=json.dumps(body,ensure_ascii=False,separators=(',',':'),sort_keys=True).encode()
    return raw+b'|'+f'{zlib.crc32(raw)&0xffffffff:08x}'.encode()


def decode(frame):
    if not isinstance(frame,(bytes,bytearray)) or b'|' not in frame:raise BridgeFault('frame_format')
    raw,checksum=bytes(frame).rsplit(b'|',1)
    try: expected=int(checksum.decode(),16); body=json.loads(raw)
    except Exception as exc:raise BridgeFault('frame_encoding') from exc
    if zlib.crc32(raw)&0xffffffff!=expected:raise BridgeFault('frame_crc')
    if body.get('v')!=1 or not isinstance(body.get('kind'),str) or not isinstance(body.get('seq'),int):raise BridgeFault('frame_schema')
    if not _finite([body.get('time_s')]):raise BridgeFault('frame_time')
    return body


@dataclass
class LinkStats:
    accepted:int=0
    dropped:int=0
    stale:int=0
    duplicate:int=0
    crc_errors:int=0


class STM32Endpoint:
    """Actuator-side acceptance and watchdog; stale input becomes STOP."""
    def __init__(self,*,watchdog_s=.160):
        if not math.isfinite(watchdog_s) or watchdog_s<=0:raise ValueError('invalid watchdog')
        self.watchdog_s=watchdog_s;self.last_seq=-1;self.last_time=-math.inf
        self.last_command=(0.,0.,0.);self.last_kind='stop';self.stats=LinkStats()

    def receive(self,frame,now_s):
        if not math.isfinite(now_s):raise ValueError('invalid receiver time')
        try:message=decode(frame)
        except BridgeFault as exc:
            self.stats.crc_errors+=1;self.stats.dropped+=1;self.stop('decode_'+str(exc));return False
        seq,time_s=message['seq'],message['time_s']
        if seq<=self.last_seq:
            self.stats.duplicate+=1;self.stats.dropped+=1;self.stop('duplicate');return False
        if time_s>now_s+.032 or now_s-time_s>self.watchdog_s:
            self.stats.stale+=1;self.stats.dropped+=1;self.stop('stale');return False
        payload=message['payload']
        if message['kind']=='motion':
            command=tuple(payload.get(k) for k in ('vx','vy','wz')) if isinstance(payload,dict) else ()
            if len(command)!=3 or not _finite(command) or max(abs(v) for v in command)>.5:
                self.stats.dropped+=1;self.stop('motion_schema');return False
            self.last_command=command;self.last_kind='motion'
        elif message['kind']=='stop':self.stop('remote')
        elif message['kind'] in ('vision','radar'):pass
        else:self.stats.dropped+=1;self.stop('kind');return False
        self.last_seq=seq;self.last_time=time_s;self.stats.accepted+=1;return True

    def tick(self,now_s):
        if not math.isfinite(now_s):raise ValueError('invalid receiver time')
        if now_s-self.last_time>self.watchdog_s:self.stop('watchdog')
        return self.last_command

    def stop(self,reason):
        self.last_command=(0.,0.,0.);self.last_kind='stop:'+str(reason)


class RaspberryPiEndpoint:
    """Perception/planning-side sequence source."""
    def __init__(self):self.seq=0

    def motion(self,time_s,vx,vy,wz):
        if not _finite((vx,vy,wz)):raise ValueError('invalid motion')
        frame=encode('motion',self.seq,time_s,{'vx':float(vx),'vy':float(vy),'wz':float(wz)})
        self.seq+=1;return frame

    def stop(self,time_s):
        frame=encode('stop',self.seq,time_s,{});self.seq+=1;return frame

    def observation(self,kind,time_s,payload):
        if kind not in ('vision','radar'):raise ValueError('invalid observation kind')
        frame=encode(kind,self.seq,time_s,payload);self.seq+=1;return frame


class FaultInjector:
    """Deterministic transport fault injection for bounded safety runs."""
    def __init__(self,*,drop_start=None,drop_count=0,corrupt_seq=None,duplicate_seq=None):
        if not isinstance(drop_count,int) or drop_count<0:raise ValueError('invalid bridge fault count')
        if drop_start is not None and (not isinstance(drop_start,int) or drop_start<0):raise ValueError('invalid bridge fault start')
        for value in (corrupt_seq,duplicate_seq):
            if value is not None and (not isinstance(value,int) or value<0):raise ValueError('invalid bridge fault sequence')
        self.drop_start=drop_start;self.drop_count=drop_count
        self.corrupt_seq=corrupt_seq;self.duplicate_seq=duplicate_seq;self.transmitted=0

    def apply(self,frame,seq):
        batch=self.apply_batch(frame,seq)
        return batch[0] if batch else None

    def apply_batch(self,frame,seq):
        self.transmitted+=1
        if self.drop_start is not None and self.drop_start<=seq<self.drop_start+self.drop_count:return []
        if self.corrupt_seq==seq:frame=frame[:-1]+(b'0' if frame[-1:]!=b'0' else b'1')
        if self.duplicate_seq==seq:return [frame,frame]
        return [frame]

    def config(self):
        return {'drop_start':self.drop_start,'drop_count':self.drop_count,
                'corrupt_seq':self.corrupt_seq,'duplicate_seq':self.duplicate_seq}
