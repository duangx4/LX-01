"""Protocol and single-sensor regressions; fixtures are synthetic, not captures."""
import json
import math
from pathlib import Path
import struct
import tempfile
import types
import unittest

from simulation.webots.mecanum.ld19p import Decoder, Point, crc8, decode_packet
from simulation.webots.mecanum.lidar_model import profile, scan_options, coverage_options, simulated_scan, due
from simulation.webots.mecanum.perception import decode_scan
from simulation.webots.mecanum.coverage import Coverage
from simulation.webots.mecanum.core import load_robot
from simulation.webots.mecanum.scene import generate


def packet(start=35900,end=100,timestamp=29999,distance=1000,intensity=200):
    data=struct.pack('<BBHH',0x54,0x2c,3600,start)
    data+=struct.pack('<HB',distance,intensity)*12
    data+=struct.pack('<HH',end,timestamp)
    return data+bytes([crc8(data)])


class LidarTests(unittest.TestCase):
    def test_clockwise_units_and_wrap(self):
        row=decode_packet(packet())
        self.assertEqual(row['scan_hz'],10)
        self.assertEqual(row['timestamp_ms'],29999)
        self.assertEqual(row['points'][0].angle_clockwise_deg,359)
        self.assertEqual(row['points'][-1].angle_clockwise_deg,1)
        self.assertAlmostEqual(row['points'][1].angle_clockwise_deg,359+2/11)
        self.assertAlmostEqual(Point(90,1,255).xyz()[1],-1.)

    def test_fragmentation_noise_corruption_and_timestamp_rollover(self):
        bad=bytearray(packet());bad[20]^=1
        stream=b'noise\x54'+bytes(bad)+packet()+packet(timestamp=0)
        decoder=Decoder();rows=[]
        for byte in stream:rows+=decoder.feed(bytes([byte]))
        self.assertEqual([p['timestamp_ms'] for p in rows],[29999,0])
        self.assertGreater(decoder.bad_packets,0)
        self.assertLess(len(decoder.buffer),47)

    def test_bad_fields_and_truncated_packets_rejected(self):
        for data in (packet()[:-1],packet(start=36000),packet(timestamp=30000)):
            with self.assertRaises(ValueError):decode_packet(data)
        decoder=Decoder();self.assertEqual(decoder.feed(packet()[:20]),[])
        self.assertEqual(len(decoder.feed(packet()[20:])),1)

    def test_crc_matches_manual_polynomial_check_values(self):
        self.assertEqual([crc8(bytes([v])) for v in range(8)],
                         [0x00,0x4d,0x9a,0xd7,0x79,0x34,0xe3,0xae])

    def test_invalid_uart_returns_are_not_free_space(self):
        for distance,intensity in ((0,255),(29,255),(12001,255),(1000,0)):
            point=decode_packet(packet(distance=distance,intensity=intensity))['points'][0]
            self.assertFalse(point.valid);self.assertIsNone(point.xyz())

    def test_sensor_blind_returns_block_coverage(self):
        spec=profile('stl19p');n=spec['horizontal_resolution']
        sensor=types.SimpleNamespace(getRangeImage=lambda:[.015]*n,
            getPointCloud=lambda:[types.SimpleNamespace(x=.015,y=0,z=0)]*n)
        points,ranges=simulated_scan(sensor,spec)
        self.assertEqual(ranges,[0.]*n)
        self.assertEqual(decode_scan(points,ranges,**scan_options(spec)),[(math.inf,)*3]*n)
        coverage=Coverage(offset=(0,0))
        self.assertTrue(coverage.observe(ranges,(0,0,0),1.,**coverage_options(spec)))
        self.assertEqual(coverage.free,{})
        self.assertFalse(coverage.permits((0,0,0),(.1,0,0),1.,load_robot()['params'])['allowed'])

    def test_profile_resolution_range_cadence_and_staleness(self):
        spec=profile('stl19p');n=spec['horizontal_resolution']
        self.assertEqual(n/(spec['sample_period_ms']/1000),5000)
        self.assertFalse(due(.064,0.,spec));self.assertTrue(due(.096,0.,spec))
        self.assertEqual(len(decode_scan([(3.,0,0)]*n,[3.]*n,**scan_options(spec))),n)
        with self.assertRaises(ValueError):decode_scan([(3.,0,0)]*n,[13.]*n,**scan_options(spec))
        coverage=Coverage(offset=(0,0))
        self.assertTrue(coverage.observe([math.inf]*n,(0,0,0),1.,**coverage_options(spec)))
        self.assertNotIn((0,0),coverage.free)
        self.assertEqual(coverage.permits((0,0,0),(.1,0,0),1.3,load_robot()['params'])['reason'],'missing_or_stale_scan')
        self.assertFalse(coverage.observe([math.nan]*n,(0,0,0),2.,**coverage_options(spec)))

    def test_single_scene_and_custom_mount_do_not_create_rear_device(self):
        with tempfile.TemporaryDirectory() as tmp:
            paths,_,_=generate(tmp,handling=True,lidar_model='stl19p',lidar_position=(.19,0,.08))
            world=paths['world'].read_text(encoding='utf-8');scene=json.loads(paths['scene'].read_text(encoding='utf-8'))
            self.assertEqual(world.count('Lidar {'),1)
            self.assertNotIn('navigation_lidar_rear',scene)
            self.assertEqual(scene['navigation_lidar']['translation_m'],[.19,0,.08])
            self.assertEqual(scene['navigation_lidar']['min_range_m'],.03)
            self.assertIn('horizontalResolution 480',world)
            with self.assertRaises(ValueError):generate(tmp,lidar_model='stl19p',lidar_mount='corner_low')
            with self.assertRaises(ValueError):generate(tmp,lidar_model='stl19p',lidar_position=(0,0,math.nan))


if __name__=='__main__':unittest.main()
