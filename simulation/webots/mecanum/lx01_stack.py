"""Place a second-batch free workpiece on its assigned first-batch workpiece."""
import json
import math

def shared_contacts(first, second):
    points = {tuple(round(value, 7) for value in point.point) for point in first.getContactPoints()}
    return [point.point for point in second.getContactPoints()
            if tuple(round(value, 7) for value in point.point) in points]


def place_on_lower(robot, label, lower_id, lower_node, mark):
    """Drive to the fixed ring in the parked body frame. Contact observations gate release."""
    if robot.material.getId() == lower_node.getId():
        raise ValueError("two distinct physical pieces are required for a stack")
    support = f"stack_base_{lower_id}"
    floor = robot.floor
    robot.contact_nodes[support] = lower_node
    dx, dy = mark[0] - robot.drive.pose[0], mark[1] - robot.drive.pose[1]
    c, s = math.cos(robot.drive.pose[2]), math.sin(robot.drive.pose[2])
    x, y = c * dx + s * dy, -s * dx + c * dy

    def base_grounded():
        return any(abs(p[2]) <= .001 for p in shared_contacts(lower_node, floor))

    try:
        robot.seek_support(label, x, y, .090, support, support_ready=base_grounded)
        robot.open_supported(label + "_open", support)
        robot.xyz(label + "_withdraw", (x, y, robot.travel_z))
        robot.phase = label + "_settle"
        steps = math.ceil(600 / robot.dt)
        both_supported = 0
        peak_offset = peak_tilt = 0.
        with (robot.out / "stack_trace.jsonl").open("a", encoding="utf8") as stream:
            for _ in range(steps):
                robot.step()
                base = lower_node.getPosition()
                top = robot.material.getPosition()
                offset = math.dist(base[:2], top[:2])
                tilt = max(math.degrees(math.acos(max(-1., min(1., node.getOrientation()[8]))))
                           for node in (lower_node, robot.material))
                base_points = shared_contacts(lower_node, floor)
                upper_points = robot.contact_locations[support]
                joint_support = (any(abs(p[2]) <= .001 for p in base_points)
                                 and any(abs(p[2] - (base[2] + .030)) <= .001 for p in upper_points))
                both_supported += int(joint_support)
                peak_offset, peak_tilt = max(peak_offset, offset), max(peak_tilt, tilt)
                row = dict(t=robot.s.getTime(), label=label, lower_id=lower_id, upper_id=getattr(robot, "material_id", None),
                           upper_node_id=robot.material.getId(), lower_node_id=lower_node.getId(),
                           upper=top, lower=base, mark=list(mark), tilt_deg=tilt,
                           upper_contacts=sorted(robot.ids), base_floor_points=base_points, between=upper_points)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                if (robot.ids - {support} or math.dist(base[:2], mark) > .010 or
                        offset > .010 or tilt > 3. or abs(top[2] - base[2] - .060) > .0015):
                    raise RuntimeError(f"stack shifted or acquired another support at {label}")
        if both_supported < .8 * steps:
            raise RuntimeError(f"two-layer support not sustained at {label}: {both_supported}/{steps}")
        robot.note("stack_settled", lower_id=lower_id, lower_node_id=lower_node.getId(),
                   upper_node_id=robot.material.getId(), steps=steps, supported_steps=both_supported,
                   peak_offset_m=peak_offset, peak_tilt_deg=peak_tilt, mark_world_m=mark)
    finally:
        del robot.contact_nodes[support]
        robot.released_on = None
