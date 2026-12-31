"""Webots camera acquisition and projection using fixture-specific extrinsics."""
import math

import numpy as np

from raspberry_pi.vision import (
    _broken_dark_cap, dark_carrier_caps, decode_task, detect_blocks, parse_task,
)


def camera_bgr(camera):
    image = camera.getImage()
    if image is None: raise ValueError('camera frame unavailable')
    return np.frombuffer(image,dtype=np.uint8).reshape(camera.getHeight(),camera.getWidth(),4)[:,:,:3].copy()


def project_down(pixel, width, height, fov, yaw, radius, tool_z, plane_z):
    """Known assumed camera extrinsics + measured joints; ray/height-plane intersection.

    Camera: tool + (0,.16,.25) in yaw frame; local +X points down.
    Object plane height is an explicit station assumption, never scene lookup.
    """
    values=(*pixel,width,height,fov,yaw,radius,tool_z,plane_z)
    if not all(math.isfinite(v) for v in values) or not 0<fov<math.pi or width<=0 or height<=0:
        raise ValueError('invalid projection')
    depth=tool_z+.25-plane_z
    if depth<=0: raise ValueError('camera below measurement plane')
    focal=width/(2*math.tan(fov/2))
    x=radius-(pixel[1]-(height-1)/2)*depth/focal
    y=.16-(pixel[0]-(width-1)/2)*depth/focal
    c,s=math.cos(yaw),math.sin(yaw)
    return (c*x-s*y,s*x+c*y)
