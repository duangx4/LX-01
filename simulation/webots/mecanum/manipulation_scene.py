"""Optional articulated handling fixture in the existing mecanum world.

All arm dimensions are assumptions. Connector grasp is an explicit ideal latch,
not a model of frictional finger contact. Materials otherwise use rigid dynamics.
"""
from __future__ import annotations
import math
from ..arena.material import material_collision, material_shape
from ..arena.world import _box_shape, _cylinder_shape, _indent, _vec


def replace_def(world, name, replacement):
    start = world.index('DEF '+name+' ')
    opening = world.index('{', start)
    depth = 1
    end = opening+1
    while depth:
        if world[end] == '{': depth += 1
        if world[end] == '}': depth -= 1
        end += 1
    return world[:start]+replacement+world[end:]


def arm_node(motion_profile="baseline"):
    from .motion_profile import get_profile
    params = get_profile(motion_profile)
    speeds = params["joints"]
    servo_control = f' controlPID {params["tool_position_p"]} 0 0' if "tool_position_p" in params else ""
    palm = _box_shape((.035,.10,.012),(.32,.35,.38))
    finger = _box_shape((.025,.008,.04),(.5,.52,.55))
    # Three 50 mm circular bases fit inside the legacy tray at 52 mm slot radius.
    tray = _cylinder_shape(.098,.008,(.35,.38,.42))
    return f'''
Camera {{ translation .14 0 .30 name "task_front_camera"
  width 640 height 480 fieldOfView 1.0 near .015 far 3 antiAliasing TRUE }}
DEF ARM_YAW HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 0 1 anchor 0 0 .10 }}
  device [ RotationalMotor {{ name "arm_yaw" {servo_control} maxVelocity {speeds["yaw"]} maxTorque 100 }} PositionSensor {{ name "arm_yaw_sensor" }} ]
  endPoint Solid {{ translation 0 0 .10 name "arm_rotation_link" children [
    Transform {{ translation 0 0 .08 children [ {_box_shape((.025,.025,.18),(.4,.42,.45))} ] }}
    SliderJoint {{
      jointParameters JointParameters {{ axis 0 0 1 minStop -.12 maxStop .14 }}
      device [ LinearMotor {{ name "arm_lift" {servo_control} maxVelocity {speeds["lift"]} maxForce 100 }} PositionSensor {{ name "arm_lift_sensor" }} ]
      endPoint Solid {{ translation 0 0 .08 name "arm_lift_link" children [
        SliderJoint {{
          jointParameters JointParameters {{ axis 1 0 0 minStop 0 maxStop .36 }}
          device [ LinearMotor {{ name "arm_reach" {servo_control} maxVelocity {speeds["reach"]} maxForce 100 }} PositionSensor {{ name "arm_reach_sensor" }} ]
          endPoint DEF ARM_TOOL Solid {{ translation .06 0 0 name "arm_tool_link" children [
            Transform {{ translation 0 0 .024 children [ {palm} ] }}
            Transform {{ translation 0 .041 -.008 children [ {finger} ] }}
            SliderJoint {{
              jointParameters JointParameters {{ axis 0 1 0 minStop 0 maxStop .018 }}
              device [ LinearMotor {{ name "arm_grip" {servo_control} maxVelocity {speeds["grip"]} maxForce 20 }} PositionSensor {{ name "arm_grip_sensor" }} ]
              endPoint Solid {{ translation 0 -.041 -.008 name "gripper_finger" children [ {finger} ] }}
            }}
            Connector {{ name "grasp_latch" model "task_block" type "active"
              rotation 0 1 0 1.570796327 distanceTolerance .008
              axisTolerance .15 rotationTolerance 3.141592653589793 snap FALSE }}
            Camera {{ translation 0 .16 .25 rotation 0 1 0 1.570796327
              name "task_arm_camera" width 640 height 480 fieldOfView 1.3 near .015 far 1.2 antiAliasing TRUE }}
          ] }}
        }}
      ] }}
    }}
  ] }}
}}
HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 0 1 anchor -.04 0 .132 }}
  device [ RotationalMotor {{ name "tray_yaw" {servo_control} maxVelocity {speeds["tray"]} maxTorque 100 }} PositionSensor {{ name "tray_yaw_sensor" }} ]
  endPoint DEF TASK_TRAY Solid {{ translation -.04 0 .132 name "material_tray" children [ {tray} ]
    boundingObject Cylinder {{ radius .098 height .008 }}
  }}
}}
'''


def task_board(world, texture_path):
    # Local plane's front faces -X; its UV is oriented for the +X front camera.
    qr = f'''DEF QR_PLACEHOLDER Solid {{ translation 1.35 0 .30
      name "task_decodable_qr" children [ Shape {{
        appearance Appearance {{ material Material {{ diffuseColor 1 1 1 emissiveColor .25 .25 .25 }}
          texture ImageTexture {{ url [ "{texture_path.as_posix()}" ] filtering 0 }} }}
        geometry IndexedFaceSet {{
          coord Coordinate {{ point [ 0 -.04 -.04, 0 .04 -.04, 0 .04 .04, 0 -.04 .04 ] }}
          coordIndex [0 3 2 1 -1]
          texCoord TextureCoordinate {{ point [1 0, 0 0, 0 1, 1 1] }}
          texCoordIndex [0 3 2 1 -1]
        }}
      }} ]
    }}'''
    return replace_def(world, 'QR_PLACEHOLDER', qr)


def augment(world, layout, texture_path, material_codes=(1,2,3),raw_turntable=None):
    # Remove the visual-only blocks; dynamic blocks are independent world solids.
    for index in range(3): world = replace_def(world, 'MATERIAL_'+str(index), '')
    blocks=[]
    for item,code in zip(layout.raw_material_materials,material_codes):
        xy=item.initial_world_position
        if raw_turntable:
            xy=(xy[0]-layout.raw_material_center[0],xy[1]-layout.raw_material_center[1])
        blocks.append(block_source(code,code,xy,layout.colors[str(code)]['rgb'],
                                   dynamic=not bool(raw_turntable),z=.075 if raw_turntable else .12))
    angle=0.
    if raw_turntable:
        from .raw_turntable import TurntableMotion
        angle=TurntableMotion(**raw_turntable).angle(0.)
    disc = f'''DEF TURNTABLE Solid {{
      translation 0 1.27 .045 name "stationary_pick_fixture"
      rotation 0 0 1 {angle}
      children [ {_cylinder_shape(.15,.09,(.32,.32,.35))}
        {''.join(blocks) if raw_turntable else ''}
      ]
      boundingObject Cylinder {{ radius .15 height .09 }}
    }}'''
    world = replace_def(world, 'TURNTABLE', disc)
    world = task_board(world, texture_path)
    if raw_turntable:world=world.replace('name "stationary_pick_fixture"','name "rotating_ideal_material_carrier"')
    return world+'\n'+('' if raw_turntable else '\n'.join(blocks))+'\n'


def block_source(item_id,code,xy,rgb,*,dynamic=True,z=.12):
    """Environment-side material loading, also used by the replenishment actor."""
    x,y=xy
    return f'''DEF TASK_BLOCK_{item_id} Solid {{
          translation {x} {y} {z} name "task_block_{item_id}"
          children [ {material_shape(rgb)}
            Connector {{ translation 0 0 .03 rotation 0 1 0 -1.570796327
              model "task_block" type "passive" name "block_latch_{item_id}" }}
          ]
          boundingObject {material_collision()}
          {'physics Physics { density -1 mass .04 }' if dynamic else 'physics NULL'}
        }}'''
