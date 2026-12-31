"""JSONL recorder and deterministic replay for the Pi/F405 bridge contract.

The file contains transport bytes (base64), transmit/receive times and whether
the transport delivered the frame. It is independent of Webots, UART and CAN
so a later hardware capture can be replayed through the same STM32Endpoint.
"""
from __future__ import annotations
import base64
import json
import math
from pathlib import Path
from .bridge import STM32Endpoint,decode


def write_log(path,records):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    previous=-math.inf
    with path.open('w',encoding='utf-8') as stream:
        for index,record in enumerate(records):
            if not isinstance(record,dict) or not math.isfinite(record['tx_time_s']) or record['tx_time_s']<previous:
                raise ValueError('nonmonotonic bridge log')
            previous=record['tx_time_s'];frame=record['frame']
            if not isinstance(frame,(bytes,bytearray)):raise ValueError('bridge log frame must be bytes')
            try:
                message=decode(frame)
                seq,kind=message['seq'],message['kind']
            except Exception:
                # A physical capture must preserve malformed frames too; the
                # replay endpoint will re-run the decoder and count the fault.
                seq=record.get('seq',-1);kind=record.get('kind','unknown')
                if not isinstance(seq,int) or seq<0 or not isinstance(kind,str):
                    raise ValueError('invalid bridge log frame metadata')
            rx_time=float(record.get('rx_time_s',record['tx_time_s']))
            if not math.isfinite(rx_time) or rx_time<record['tx_time_s']:raise ValueError('invalid bridge receive time')
            row={'index':index,'tx_time_s':float(record['tx_time_s']),'rx_time_s':rx_time,
                 'delivered':bool(record.get('delivered',True)),'seq':seq,'kind':kind,
                 'frame_b64':base64.b64encode(bytes(frame)).decode('ascii')}
            stream.write(json.dumps(row,separators=(',',':'))+'\n')


def replay_log(path,endpoint=None):
    endpoint=endpoint or STM32Endpoint();rows=[];previous=-math.inf
    for line_number,line in enumerate(Path(path).read_text(encoding='utf-8').splitlines(),start=1):
        try:
            row=json.loads(line)
        except (TypeError,ValueError,json.JSONDecodeError) as exc:
            raise ValueError(f'invalid replay JSON at line {line_number}') from exc
        if not isinstance(row,dict): raise ValueError(f'invalid replay row at line {line_number}')
        tx=row.get('tx_time_s');rx=row.get('rx_time_s')
        if (isinstance(tx,bool) or not isinstance(tx,(int,float)) or not math.isfinite(tx)
                or isinstance(rx,bool) or not isinstance(rx,(int,float)) or not math.isfinite(rx)
                or tx<previous or rx<tx):
            raise ValueError('invalid replay timestamps')
        delivered=row.get('delivered')
        seq=row.get('seq');kind=row.get('kind');encoded=row.get('frame_b64')
        if (not isinstance(delivered,bool) or isinstance(seq,bool) or not isinstance(seq,int) or seq<0
                or not isinstance(kind,str) or not kind or not isinstance(encoded,str)):
            raise ValueError('invalid replay row metadata')
        previous=tx
        try:
            frame=base64.b64decode(encoded,validate=True)
        except Exception as exc:
            raise ValueError(f'invalid replay frame at line {line_number}') from exc
        accepted=endpoint.receive(frame,rx) if delivered else False
        command=endpoint.tick(rx)
        rows.append({'index':row.get('index',line_number-1),'seq':seq,'delivered':delivered,
                     'accepted':accepted,'command':command,'kind':kind})
    return {'rows':rows,'stats':endpoint.stats.__dict__.copy(),
            'last_command':endpoint.last_command,'last_kind':endpoint.last_kind}


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('path')
    args=parser.parse_args();print(json.dumps(replay_log(args.path),ensure_ascii=False,indent=2))
