"""Documented STL-19P profile; installation is an unmeasured experiment.

Source: LDROBOT STL-19P Datasheet/Development Manual v1.0, supplied by Wit.
Nominal 5000 points/s, 10 Hz, 500 points/revolution. Webots uses 32 ms control
steps: 96 ms / 480 rays preserves 5000 points/s at 10.4167 Hz (within 6..13).
Snapshots are ideal simultaneous rays, not rolling scans or calibrated noise.
"""
import math


def profile(name='generic'):
    if name == 'generic':
        return dict(model=name, horizontal_resolution=720, min_range_m=.02,
                    max_range_m=2.5, sample_period_ms=32, range_margin_m=0.,
                    scope='legacy generic ideal scan, not a hardware model')
    if name != 'stl19p':
        raise ValueError('unknown lidar model')
    return dict(model=name, vendor_names=['D500', 'LD19P', 'STL-19P'],
                horizontal_resolution=480, min_range_m=.03, max_range_m=12.,
                sample_period_ms=96, range_margin_m=.02, point_rate_hz=5000,
                nominal_scan_hz=10., nominal_points_per_turn=500,
                simulated_scan_hz=1000/96, uart_baud=230400,
                frame_bytes=47, installation_status='assumed_position_pending',
                scope='one sensor; ideal snapshots at 96 ms, no rolling distortion, reflectivity or calibrated noise')


def sensor_specs(scene):
    result=[dict(name='navigation_lidar', **scene['navigation_lidar'])]
    if scene.get('navigation_lidar_rear'):
        result.append(dict(name='navigation_lidar_rear', **scene['navigation_lidar_rear']))
    result.extend(scene.get('navigation_lidar_additional', []))
    return result


def scan_options(spec):
    return dict(expected=spec.get('horizontal_resolution',720),
                min_range=spec.get('min_range_m',.02),
                max_range=spec.get('max_range_m',2.5),
                allow_unknown=spec.get('model')=='stl19p')


def coverage_options(spec):
    return dict(**scan_options(spec), range_margin=spec.get('range_margin_m',0.))


def simulated_scan(sensor, spec):
    """Keep below-blind-range hits UNKNOWN (zero), never turn them into free rays.

The renderer sees down to 1 mm so a close occluder cannot disappear as +inf.
Only Webots' explicit +inf means no hit; real UART invalids remain zero.
"""
    ranges=list(sensor.getRangeImage())
    points=[(p.x,p.y,p.z) for p in sensor.getPointCloud()]
    if spec.get('model')=='stl19p':
        for i,d in enumerate(ranges):
            if math.isfinite(d) and 0<=d<spec['min_range_m']:
                ranges[i]=0.;points[i]=(math.inf,)*3
    return points,ranges


def due(now, previous, spec):
    return previous is None or now-previous+1e-9 >= spec.get('sample_period_ms',32)/1000
