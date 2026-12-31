"""Offline STL-19P / LD19P UART decoder, independently written from the manual.

Does not open a serial port or send commands. Run as a module with a binary
capture path to emit JSON packets. Device time wraps at 30000 ms; host receive
time and pose association are deliberately not fabricated by this decoder.
"""
from dataclasses import dataclass
import json
import math
import struct


def crc8(data):
    value=0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value=((value<<1) ^ (0x4d if value & 0x80 else 0)) & 0xff
    return value


@dataclass(frozen=True)
class Point:
    angle_clockwise_deg: float
    distance_m: float
    intensity: int

    @property
    def valid(self):
        return .03 <= self.distance_m <= 12. and self.intensity > 0

    def xyz(self):
        if not self.valid:return None
        angle=math.radians(self.angle_clockwise_deg)
        return (self.distance_m*math.cos(angle),-self.distance_m*math.sin(angle),0.)


def decode_packet(data):
    if len(data)!=47 or data[:2]!=b'\x54\x2c':raise ValueError('packet_header_or_length')
    if crc8(data[:-1])!=data[-1]:raise ValueError('packet_crc')
    speed,start=struct.unpack_from('<HH',data,2)
    end,timestamp=struct.unpack_from('<HH',data,42)
    if start>=36000 or end>=36000 or timestamp>=30000 or speed==0:
        raise ValueError('packet_fields')
    span=(end-start)%36000
    points=[]
    for i in range(12):
        distance,intensity=struct.unpack_from('<HB',data,6+3*i)
        points.append(Point(((start+span*i/11)/100)%360,distance/1000,intensity))
    return dict(speed_deg_s=speed, scan_hz=speed/360, timestamp_ms=timestamp, points=points)


class Decoder:
    """Fragmented byte stream with one-byte resync after corruption."""
    def __init__(self):
        self.buffer=bytearray();self.bad_packets=0;self.discarded_bytes=0

    def feed(self,data):
        self.buffer.extend(data);packets=[]
        while len(self.buffer)>=2:
            if self.buffer[:2]!=b'\x54\x2c':
                del self.buffer[0];self.discarded_bytes+=1;continue
            if len(self.buffer)<47:break
            try:packet=decode_packet(self.buffer[:47])
            except ValueError:
                self.bad_packets+=1;del self.buffer[0];self.discarded_bytes+=1
            else:
                packets.append(packet);del self.buffer[:47]
        return packets


def main():
    import argparse
    from dataclasses import asdict
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',help='raw UART bytes; no hardware is opened')
    args=parser.parse_args();decoder=Decoder()
    with open(args.capture,'rb') as stream:
        while block:=stream.read(4096):
            for packet in decoder.feed(block):
                packet['points']=[dict(**asdict(p),valid=p.valid,xyz=p.xyz()) for p in packet['points']]
                print(json.dumps(packet))


if __name__=='__main__':main()
