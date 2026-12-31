"""LX-01 lower servo horn and STL-19P scan geometry in chassis coordinates."""
import math


PIVOT = (.1325, .062694297, .013113254)
SENSOR_OFFSET = (-.00715, -.062185606, .0272)
ZERO_YAW = math.pi / 2
# Zero is the STEP export pose. Stroke and rate await hardware measurements.
DEFAULT_DEPLOY_RAD = math.pi / 2
MOTOR = "lidar_deploy_motor"
SENSOR = "lidar_deploy_sensor"


def extrinsics(angle_rad):
    """Chassis-relative (x, y, z, yaw) from measured hinge position in radians."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    x, y, z = SENSOR_OFFSET
    return (PIVOT[0] + c*x - s*y, PIVOT[1] + s*x + c*y,
            PIVOT[2] + z, ZERO_YAW + angle_rad)


def joint_node(lidar):
    """Kinematic pivot for the handling fixture, matching the STEP assembly pivot."""
    pivot = " ".join(str(v) for v in PIVOT)
    return f'''HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 0 1 anchor {pivot} }}
  device [
    RotationalMotor {{ name "{MOTOR}" minPosition 0 maxPosition {DEFAULT_DEPLOY_RAD} maxVelocity 1.5 maxTorque 1 sound "" }}
    PositionSensor {{ name "{SENSOR}" }}
  ]
  endPoint Solid {{
    name "station lidar on lower horn"
    translation {pivot}
    children [
      Pose {{ translation -.003575 -.031092803 0 rotation 0 0 1 -.11448
        children [ Shape {{ appearance PBRAppearance {{ baseColor .25 .44 .45 }}
                            geometry Box {{ size .014 .076 .006 }} }} ] }}
      {lidar}
    ]
  }}
}}'''
