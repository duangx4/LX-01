"""Contact-gated processing of one tray at the three official roughing marks."""
import math
from .lx01_task_display import display_confirmation

from ..arena.layout import build_layout
from ..arena.model import load_config
from .lx01_mobile import RAW, STAGING


def stow(robot, phase):
    robot.move(phase, arm_yaw=0., arm_reach=-.07, arm_lift=0.)


def target_from_odometry(robot, mark):
    bx, by, yaw = robot.drive.pose
    dx, dy = mark[0] - bx, mark[1] - by
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * dx + s * dy, -s * dx + c * dy, .030)


def roughing_batch(robot, batch_index, order, rings):
    """Move all pieces to distinct rings, then retrieve each into its original seat.

    order has physical piece IDs, including batch identity. rings are 1-based
    positions from the task code. The cargo adapter supplies select, slots and
    store; all actual pickups use the same sensed two-jaw contact routine.
    """
    if not 1 <= len(order) <= 3 or len(rings) != len(order):
        raise ValueError("roughing requires one ring per carried piece")
    if len(set(order)) != len(order) or len(set(rings)) != len(rings) or any(r not in (1, 2, 3) for r in rings):
        raise ValueError("duplicate piece or invalid roughing ring")
    if list(order) != robot.slots[:len(order)]:
        raise RuntimeError("roughing tray does not match the scanned batch")

    marks = build_layout(load_config(verify_rule_hash=False)).roughing_placements
    # Turn in the wide southwest intersection, then face +Y so the arm
    # approaches the south wall in the same relative pose as at staging.
    corner = (STAGING[0], -.880)
    prefix = f"b{batch_index + 1}_rough"
    stow(robot, prefix + "_stow")
    robot.go(prefix + "_nw", (corner[0], RAW[1], 0.), transit=True)
    robot.go(prefix + "_sw", (*corner, 0.), transit=True)
    robot.go(prefix + "_turn", (*corner, math.pi / 2), transit=True)
    for slot, (piece, ring) in enumerate(zip(order, rings)):
        name = f"{prefix}_place_{slot + 1}"
        mark = marks[ring - 1]
        dock = (mark[0], corner[1], math.pi / 2)
        if slot == 0:
            from .lx01_station_stops import step_station_stop
            step_station_stop(robot, "roughing", dock)
        else:
            robot.next_ring(name + "_dock", dock)
        robot.select(slot, piece, floor_mark=mark)
        robot.slots[slot] = None
        robot.pickup(name + "_from_tray", robot.owned_seat(slot), merge_lift=robot.merge_lift)
        robot.offload(label=name, mark=mark)
        display_confirmation(robot, "rough_place", piece)
        if not robot.gcs_pace:
            stow(robot, name + "_stow")
    for piece, ring in zip(order, rings):
        item = robot.pieces[piece]
        xyz = item.getPosition()
        if math.dist(xyz[:2], marks[ring - 1]) > .010 or abs(xyz[2] - .030) > .001:
            raise RuntimeError(f"piece {piece} left roughing ring {ring}")
    robot.note("roughing_batch_placed", batch_index=batch_index, piece_ids=list(order), rings=list(rings))
    for slot, (piece, ring) in enumerate(zip(order, rings)):
        name = f"{prefix}_recover_{slot + 1}"
        mark = marks[ring - 1]
        robot.next_ring(name + "_dock", (mark[0], corner[1], math.pi / 2),
                        over_seated_piece=slot > 0)
        robot.select(slot, piece, floor_mark=mark)
        robot.pickup(name + "_from_floor", target_from_odometry(robot, mark),
                     merge_lift=robot.merge_lift)
        display_confirmation(robot, "rough_pick", piece)
        robot.store(slot)
        robot.slots[slot] = piece
        if slot == len(order) - 1 or not robot.gcs_pace:
            stow(robot, name + "_stow")
    robot.note("roughing_batch_recovered", batch_index=batch_index, piece_ids=list(order), rings=list(rings))
    robot.go(prefix + "_exit", (*corner, math.pi / 2), transit=True)
    robot.go(prefix + "_west", (*corner, 0.), transit=True)
