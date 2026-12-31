"""Park the STEP vehicle next to the existing competition turntable for grasping."""
import math
import os
import random
from pathlib import Path
import shutil

from ..arena.material import material_collision, material_shape
from ..arena.world import _look_at_rotation, _vec
from .manipulation_scene import replace_def


def prepare_world_files(webots: Path, run: Path, filename: str) -> tuple[Path, str]:
    """Relocate the device world and its controller into an isolated Webots run."""
    world = run / "worlds" / filename
    world.parent.mkdir(parents=True)
    controller = webots / "controllers/lx01_controller/lx01_controller.py"
    local_controller = run / "controllers/lx01_controller" / controller.name
    local_controller.parent.mkdir(parents=True)
    shutil.copyfile(controller, local_controller)

    source = (webots / "worlds/lx01.wbt").read_text(encoding="utf-8")
    try:
        proto = Path(os.path.relpath(webots / "protos/Lx01.proto", world.parent)).as_posix()
    except ValueError:
        # Temporary test runs may be created on another Windows drive. Webots
        # accepts an absolute forward-slash path, which keeps the source proto
        # and its sibling mesh tree in place without a cross-drive relpath.
        proto = (webots / "protos/Lx01.proto").as_posix()
    source = source.replace('"../protos/Lx01.proto"', f'"{proto}"')
    return world, source


def payload_conditions(seed: int) -> dict:
    """Bench stress assumptions; surface friction and chassis acceleration await measurement."""
    rng = random.Random(seed)
    friction = rng.uniform(0.10, 0.45)
    angle = rng.uniform(-math.pi, math.pi)
    radius = 0.00040 * math.sqrt(rng.random())
    return {
        "seed": seed,
        "seat_friction": friction,
        "drop_offset_tray_m": [radius * math.cos(angle), radius * math.sin(angle)],
        "chassis_acceleration_m_s2": rng.uniform(1.0, 3.5),
        "pulse_duration_s": 0.20,
        "cruise_duration_s": 0.20,
        "assumptions": "Uniform friction 0.10-0.45, area-uniform release offset within 0.40 mm, uniform acceleration 1.0-3.5 m/s2. Parked-body equivalent translational inertia.",
    }


def prepare_pick_world(webots: Path, run: Path, payload=None) -> Path:
    """Make a per-run Webots project with the same arena, robot and raw-material station."""
    world, source = prepare_world_files(webots, run, "lx01_pick.wbt")
    source = source.replace("basicTimeStep 32", """basicTimeStep 4
  contactProperties [
    ContactProperties { material1 "grip" material2 "item" coulombFriction [0.85]
      maxContactJoints 20 softERP 0.2 softCFM 0.0001 bounce 0 }
    ContactProperties { material1 "item" material2 "default"
      maxContactJoints 128 softERP 0.2 softCFM 0.00005 bounce 0 }
    ContactProperties { material1 "default" material2 "default"
      maxContactJoints 128 softERP 0.2 softCFM 0.00005 bounce 0 }
  ]""")
    if payload:
        marker = '    ContactProperties { material1 "grip" material2 "item"'
        tray_contact = (
            '    ContactProperties { material1 "item" material2 "payload_tray" '
            f'coulombFriction [{payload["seat_friction"]:.12g}] '
            'maxContactJoints 128 softERP 0.2 softCFM 0.00005 bounce 0 }'
        )
        source = source.replace(marker, tray_contact + "\n" + marker)
    # Give the material rigid-body physics in world coordinates. The two other
    # original station items remain on the source platter.
    source = replace_def(source, "MATERIAL_0", "")
    source = source.replace("DEF TURNTABLE Solid", "DEF PICK_SOURCE Solid")
    source = source.replace("DEF LX01 Lx01 {\n  translation 0 0 0",
                            "DEF LX01 Lx01 {\n  dynamicArm TRUE\n  translation 0.008911 0.975457 0")
    if payload:
        source = source.replace("  dynamicArm TRUE", '  dynamicArm TRUE\n  trayContactMaterial "payload_tray"')
    source = source.replace("position 0.6 -0.76 0.52", "position 0.6 0.215457 0.52")
    eye = (-.33, .32, .40)
    aim = (-.06, .06, .125)
    source = source.replace("  inspectionDevices [", f"""  inspectionDevices [
    Camera {{
      name "lx01_pick_camera"
      translation {_vec(eye)}
      rotation {_vec(_look_at_rotation(eye, aim, (0, 0, 1)))}
      width 800 height 600 fieldOfView 0.82 near 0.015 far 3
      antiAliasing TRUE
    }}""")
    source += f"""
DEF PICK_MATERIAL Solid {{
  translation 0 1.17 0.12
  contactMaterial "item"
  name "dynamic red preliminary material"
  children [ {material_shape((.8, .08, .06))} ]
  boundingObject {material_collision()}
  physics Physics {{ density -1 mass 0.04 }}
}}
"""
    world.write_text(source, encoding="utf-8", newline="\n")
    return world


def prepare_mobile_world(webots: Path, run: Path, seed: int, *, bench_destination=False, task_code=None, blank_task_board=False, revised_step=False, items=1, batches=1, gcs_pace=False) -> Path:
    world = prepare_pick_world(webots, run)
    source = world.read_text(encoding="utf-8")
    if revised_step:
        if batches == 2:
            # Keep settled workpieces awake from jaw opening through stack verification.
            source = source.replace("  basicTimeStep 4", "  basicTimeStep 4\n  physicsDisableTime 8", 1)
        from .lx01_pick import GARAGE_JOINTS
        source = source.replace("Lx01.proto\"", "Lx01Rev2.proto\"").replace("DEF LX01 Lx01 {", "DEF LX01 Lx01Rev2 {")
        source = source.replace("DEF LX01 Lx01Rev2 {", "DEF LX01 Lx01Rev2 {\n"
                                f"  startArmYaw {GARAGE_JOINTS['arm_yaw']}\n"
                                f"  startReach {GARAGE_JOINTS['arm_reach']}\n"
                                f"  startTrayYaw {GARAGE_JOINTS['tray_yaw']}")
        if gcs_pace:
            from .lx01_gcs_pace import POSITION_GAIN, world_motor_limits
            fields = "\n".join(f"  {name} {value:.12g}" for name, value in world_motor_limits().items())
            fields += f"\n  armPositionPID {POSITION_GAIN:g} 0 0"
            source = source.replace("DEF LX01 Lx01Rev2 {", "DEF LX01 Lx01Rev2 {\n" + fields, 1)
    source = source.replace("  dynamicArm TRUE", "  dynamicArm TRUE\n  mobilePhysics TRUE\n  deployableLidar TRUE")
    source = source.replace("translation 0.008911 0.975457 0", "translation 1.05185 1.05 .001")
    source = source.replace("  contactProperties [", """  contactProperties [
    ContactProperties { material1 "roller" material2 "default" coulombFriction [0]
      maxContactJoints 12 softERP 0.2 softCFM 0.00005 bounce 0 }""")
    # Each run hides a different raw position from the robot controller.
    rng = random.Random(seed)
    x, y = rng.uniform(-.010, .010), 1.17 + rng.uniform(-.006, .006)
    source = source.replace("translation 0 1.17 0.12", f"translation {x:.8f} {y:.8f} 0.12")
    source = replace_def(source, "LX01_REFERENCE_PLATE", "")
    if task_code is not None:
        from .lx01_qr import add_task_station
        source = add_task_station(source, run, task_code, blank_task_board)
    if items == 3:
        from raspberry_pi.task_plan import competition_task
        codes = sorted(competition_task(task_code)["batches"][0]) if task_code else (1, 2, 3)
        shutil.copytree(webots / "controllers/lx01_turntable", run / "controllers/lx01_turntable",
                        ignore=shutil.ignore_patterns("__pycache__"))
        source = prepare_three_items(source, rng, codes)
    if bench_destination:
        source += """
DEF OFFLOAD_BENCH Solid {
  name "diagnostic 90 mm high contact bench"
  translation -1.125 0.15 0.045
  children [ Shape { appearance PBRAppearance { baseColor .3 .45 .36 roughness .8 }
                     geometry Cylinder { radius .055 height .09 } } ]
  boundingObject Cylinder { radius .055 height .09 }
}
"""
        if items == 3:
            source = source.replace('translation -1.125 0.15 0.045', 'translation -1.125 0 0.045').replace(
                'Cylinder { radius .055 height .09 }', 'Box { size .11 .42 .09 }')
    world.write_text(source, encoding="utf-8", newline="\n")
    return world


def prepare_three_items(source, rng, codes):
    # A free rigid body for each code; the fixture transmits torque through
    # contact friction. No item is parented to the rotating disc.
    disc = """Robot {
  name "autonomous material turntable"
  controller "lx01_turntable"
  children [ HingeJoint {
    jointParameters HingeJointParameters { axis 0 0 1 anchor 0 1.27 .045 }
    device [ RotationalMotor { name "platter_index" maxVelocity .65 acceleration .55 maxTorque 5 sound "" } ]
    endPoint DEF PICK_SOURCE Solid { translation 0 1.27 .045 name "moving raw platter"
      children [ Shape { appearance PBRAppearance { baseColor .32 .32 .35 roughness .9 }
                 geometry Cylinder { radius .15 height .09 subdivision 48 } } ]
      boundingObject Cylinder { radius .15 height .09 subdivision 48 }
      physics Physics { density -1 mass .6 }
    }
  } ]
}"""
    source = replace_def(source, "PICK_SOURCE", disc)
    source = replace_def(source, "PICK_MATERIAL", "")
    for i, code in enumerate(codes):
        angle = -math.pi / 2 - i * math.tau / 3 + rng.uniform(-.045, .045)
        x, y = .100 * math.cos(angle), 1.27 + .100 * math.sin(angle)
        name = "PICK_MATERIAL" if i == 0 else f"CARGO_{code}"
        source += free_piece(name, code, x, y)
    return source


def free_piece(name, code, x, y):
    from ..arena.model import load_config
    rgb = load_config(verify_rule_hash=False)["colors"][str(code)]["rgb"]
    return (f'\nDEF {name} Solid {{ name "free code {code}" translation {x:.8f} {y:.8f} .12 '
            f'contactMaterial "item" children [ {material_shape(rgb)} ] '
            f'boundingObject {material_collision()} physics Physics {{ density -1 mass .040 }} }}\n')
