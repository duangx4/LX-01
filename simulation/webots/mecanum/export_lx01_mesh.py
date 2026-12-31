"""Export the measured LX-01 STEP assembly to articulated, body-frame Webots STL meshes.

Usage: python export_lx01_mesh.py <STEP file> <output folder>
Dependencies: cadquery-ocp-novtk 8.0.1.1.0, numpy, fast-simplification 0.2.0.
Both supported Fusion exports are identified by SHA-256. For the revised STEP,
use simulation/webots/protos/meshes/lx01_rev2 as the output directory. Its
sibling lx01 directory supplies ten checked byte-identical meshes.
"""

import argparse
import hashlib
import json
import struct
from collections import defaultdict
from pathlib import Path

import fast_simplification
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.collections import Sequence_TDF_Label
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.XCAFDoc import XCAFDoc_ShapeTool as ST

REVISED_HASH = "ed4d7d69495475dfffab814e5dde317ef48f9149df9a9ac20a7e79e73dabff38"
SOURCE_HASH = "6247f7f7f33446ce43c3a6dd98f26665f21864a163c5b43ceb2552c89fb3e666"
REVISED_SHARED = {
    "chassis_drives", "chassis_electronics", "chassis_power", "radar_bracket",
    "radar_head", "tray", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr",
}
ORIGIN_MM = np.array([143.5, -83.5, 30.8867464])
AXES = np.array([-1, -1, 1])
BODY_PARTS = {
    # Each rotating shaft coupler follows the wheel at its physical position.
    1: "wheel_fr",
    7: "wheel_fr",
    2: "wheel_fl",
    5: "wheel_fl",
    3: "wheel_rr",
    8: "wheel_rr",
    4: "wheel_rl",
    6: "wheel_rl",
    35: "radar_bracket",
    36: "radar_bracket",
    39: "radar_head",
    56: "tray",
    65: "tray",
    76: "arm_reach",
}
REACH = {17, 26, 30, 31, 32, 33, 39, 40, 41, 42, 43, 44}


def fixed_part(path):
    k = path[0]
    if k in (17, 28, 29, 40, 75):
        return "chassis_decks"
    if k in (9, 10, 11, 12):
        # Each purchased wheel motor includes its own detachable controller PCB.
        return "chassis_electronics" if path[1] == 6 else "chassis_drives"
    if k in (34, 41, 55):
        return "chassis_drives"
    if k in (42, 43, 44, 67, 71):
        return "chassis_electronics"
    if k in (38, 54):
        return "chassis_power"
    return "chassis_hardware"


def part_for(path):
    if path[0] != 66:
        return BODY_PARTS[path[0]] if path[0] in BODY_PARTS else fixed_part(path)
    child = path[1]
    if child <= 9:
        return "arm_yaw"
    if child in (35, 37):
        return "jaw_right"
    if child in (34, 36, 38):
        return "jaw_left"
    return "arm_reach" if child in REACH else "arm_lift"


def read_assembly(step):
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(False)
    if reader.ReadFile(str(step)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError("STEP XDE import failed")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    if roots.Length() != 1:
        raise ValueError("Expected one assembly root")
    return doc, roots.Value(1)


def leaves(label, location, path):
    children = Sequence_TDF_Label()
    ST.GetComponents_s(label, children)
    if children.Length() == 0:
        name = TDataStd_Name()
        label.FindAttribute(TDataStd_Name.GetID_s(), name)
        t = location.Transformation()
        transform = np.array(
            [[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]
        )
        yield (
            path,
            name.Get().ToExtString(),
            label.Tag(),
            ST.GetShape_s(label),
            transform,
        )
    for i in range(1, children.Length() + 1):
        occurrence = children.Value(i)
        ref = TDF_Label()
        if not ST.GetReferredShape_s(occurrence, ref):
            raise ValueError(f"Missing product definition at {path + (i,)}")
        yield from leaves(
            ref, location.Multiplied(ST.GetLocation_s(occurrence)), path + (i,)
        )


def sequence(exp):
    while exp.More():
        yield exp.Current()
        exp.Next()


def triangles_of_faces(faces):
    vertices = []
    triangles = []
    offset = 0
    for raw_face in faces:
        face = TopoDS.Face(raw_face)
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if not mesh or not mesh.NbTriangles():
            continue
        tr = location.Transformation()
        pts = np.array(
            [mesh.Node(i).Transformed(tr).Coord() for i in range(1, mesh.NbNodes() + 1)]
        )
        tri = (
            np.array(
                [mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)],
                dtype=np.int32,
            )
            - 1
        )
        # Open CASCADE stores UV triangulation orientation. A reversed STEP face needs reversed winding.
        if face.Orientation() == TopAbs_REVERSED:
            tri = tri[:, [0, 2, 1]]
        vertices.append(pts)
        triangles.append(tri + offset)
        offset += len(pts)
    if not vertices:
        return None
    raw = np.vstack(vertices)
    pts, inv = np.unique(np.round(raw, 7), axis=0, return_inverse=True)
    tri = inv[np.vstack(triangles)]
    q = pts[tri]
    keep = (
        np.linalg.norm(np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), axis=1) > 1e-10
    )
    return pts, tri[keep]


def volume(points, indices):
    triangles = points[indices] - points.mean(axis=0)
    normal = np.cross(triangles[:, 1], triangles[:, 2])
    return np.einsum("ij,ij->", triangles[:, 0], normal) / 6


def bbox(v):
    return np.array([v.min(axis=0), v.max(axis=0)])


def cluster_dense_facets(pts, tri, grid):
    _, inv = np.unique(
        np.floor(pts / grid).astype(np.int32), axis=0, return_inverse=True
    )
    counts = np.bincount(inv)
    v = np.column_stack([np.bincount(inv, weights=axis) / counts for axis in pts.T])
    t = inv[tri]
    live = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 2] != t[:, 0])
    t = t[live]
    if not len(t):
        return pts, tri
    return v, t


def simplify_leaf(pts, tri):
    raw_volume = volume(pts, tri)
    bounds = bbox(pts[tri].reshape(-1, 3))
    for proportion in (0.07, 0.15, 0.32, 0.6):
        target = max(64, int(len(tri) * proportion))
        if len(tri) <= target:
            break
        v, t = fast_simplification.simplify(
            pts, tri, target_count=target, agg=7, preserve_border=True
        )
        if not len(t):
            continue
        if np.abs(bbox(v[t].reshape(-1, 3)) - bounds).max() > 0.24:
            continue
        if abs(volume(v, t) - raw_volume) <= max(abs(raw_volume) * 0.018, 0.015):
            return v, t
    return pts, tri


def prepare(shape):
    BRepMesh_IncrementalMesh(shape, 0.16, False, 0.26, False)
    # Some suppliers export tessellated closed parts as thousands of individually unsewn faces.
    # Weld all surfaces of each leaf before simplification so their coincident edges survive.
    mesh = triangles_of_faces(sequence(TopExp_Explorer(shape, TopAbs_FACE)))
    if mesh is None:
        return []
    pts, tri = mesh
    if not len(tri):
        return []
    # Supplier facet boundaries and thread detail on dense definitions cost substantial GPU time.
    # Weld within a submillimetre cell, then simplify; simple parts and small holes keep finer detail.
    pv, pt = cluster_dense_facets(pts, tri, 0.52) if len(tri) > 3600 else (pts, tri)
    v, t = simplify_leaf(pv, pt)
    return [(pts, tri, v, t)]


def stl_content(facets_m):
    faces = np.vstack(facets_m).astype("<f4")
    crosses = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    lengths = np.linalg.norm(crosses, axis=1)
    keep = lengths > 1.0e-16
    faces = faces[keep]
    normals = crosses[keep] / lengths[keep, None]
    records = np.empty(
        len(faces), dtype=[("normal", "<f4", 3), ("p", "<f4", (3, 3)), ("attr", "<u2")]
    )
    records["normal"] = normals
    records["p"] = faces
    records["attr"] = 0
    header = b"LX-01 STEP / metre, +X front, +Y left, +Z up".ljust(80, b" ")
    return header + struct.pack("<I", len(faces)) + records.tobytes(), len(faces)


def revised_home(group, transform):
    """Map revised CAD's moving assembly from the exported pose to robot joint zero.

    The yaw rail (66/1), vertical truck (66/12) and rack (66/30) establish
    the same yaw and extension reference as the original robot. Use exactly
    148 mm from the revised drawing's low position to the simulated upper stop.
    Apply one rigid transform per link, retaining the new finger mount geometry.
    """
    if group not in ("arm_yaw", "arm_lift", "arm_reach", "jaw_left", "jaw_right"):
        return transform
    cos_yaw, sin_yaw = 0.568732157121, -0.822522785980
    rotation = np.array([[cos_yaw, -sin_yaw, 0.], [sin_yaw, cos_yaw, 0.], [0., 0., 1.]])
    if group in ("arm_yaw", "arm_lift"):
        dx, dy = 61.92694835, 120.10833320
    else:
        dx, dy = 64.74362204, 159.22242327
    result = rotation @ transform
    result[:, 3] += [dx, dy, 0. if group == "arm_yaw" else 148.]
    return result


def export(step, out):
    source_hash = hashlib.sha256(step.read_bytes()).hexdigest()
    if source_hash not in (SOURCE_HASH, REVISED_HASH):
        raise ValueError(
            "Source STEP changed; verify occurrence mapping and measurement origin first"
        )
    doc, root = read_assembly(step)
    out.mkdir(parents=True, exist_ok=True)
    data = defaultdict(list)
    measurements = defaultdict(list)
    paths = defaultdict(list)
    cache = {}
    empty = []
    for path, name, tag, shape, transform in leaves(root, TopLoc_Location(), ()):
        if tag not in cache:
            cache[tag] = prepare(shape)
        group = part_for(path)
        if source_hash == REVISED_HASH and path == (77,):
            # Six planar faces form a 3 mm sheet wholly below the four-wheel plane.
            group = "under_wheel_reference"
        reference = ".".join(map(str, path))
        if not cache[tag]:
            empty.append(reference)
            continue
        paths[group].append(reference)
        if source_hash == REVISED_HASH:
            transform = revised_home(group, transform)
        rotation = transform[:, :3]
        translation = transform[:, 3]
        for pts, tri, v, t in cache[tag]:
            world = ((v @ rotation.T + translation) - ORIGIN_MM) * AXES
            raw = ((pts @ rotation.T + translation) - ORIGIN_MM) * AXES
            faces = world[t]
            if np.linalg.det(rotation) < 0:
                faces = faces[:, [0, 2, 1]]
            data[group].append(faces * 0.001)
            measurements[group].append(
                (
                    bbox(raw[tri].reshape(-1, 3)),
                    len(tri),
                    volume(pts, tri),
                    volume(v, t),
                )
            )
    stats = {}
    for group in sorted(data):
        filename = group + ".stl"
        content, count = stl_content(data[group])
        if source_hash == REVISED_HASH and group in REVISED_SHARED:
            filename = "../lx01/" + filename
            if (out / filename).read_bytes() != content:
                raise ValueError(f"Revised CAD mesh differs from shared {filename}")
        else:
            (out / filename).write_bytes(content)
        if count > 30_000:
            raise ValueError(f"{group} exceeds the 30,000 triangle Webots mesh budget")
        src = np.array([m[0] for m in measurements[group]])
        original = np.array([src[:, 0].min(axis=0), src[:, 1].max(axis=0)])
        dest = bbox(np.vstack(data[group]).reshape(-1, 3) * 1000)
        vals = np.array([m[1:] for m in measurements[group]]).sum(axis=0)
        stats[group] = dict(
            filename=filename,
            sha256=hashlib.sha256(content).hexdigest(),
            source_occurrences=paths[group],
            facets=count,
            source_facets=int(vals[0]),
            bytes=len(content),
            bbox_mm=np.round(dest, 4).tolist(),
            max_bbox_delta_mm=round(float(np.abs(dest - original).max()), 4),
            source_tessellation_volume_mm3=round(float(vals[1]), 2),
            export_volume_mm3=round(float(vals[2]), 2),
        )
        print(
            group,
            count,
            len(content),
            stats[group]["max_bbox_delta_mm"],
            flush=True,
        )
    manifest = dict(
        source_file=step.name,
        fixed_geometry_groups=[
            "chassis_decks",
            "chassis_drives",
            "chassis_electronics",
            "chassis_hardware",
            "chassis_power",
        ],
        source_sha256=source_hash,
        unit="meter",
        body_origin_step_mm=ORIGIN_MM.tolist(),
        body_axis_signs=AXES.tolist(),
        coordinate_system="body coordinates before relative joint motion, provisional front at lidar side",
        source_occurrence_numbering="one-based child indices in XDE, root-to-leaf; every geometric leaf belongs to exactly one group",
        no_faces_occurrences=empty,
        parts=stats,
    )
    if source_hash == REVISED_HASH:
        manifest["coordinate_system"] = "body coordinates at upper lift stop, yaw and reach in the original controller frame"
        manifest["reference_parts"] = {"under_wheel_reference": stats.pop("under_wheel_reference")}
        manifest["lift_limits_m"] = [-0.148, 0.]
        manifest["home_tcp_body_m"] = [-0.008693150, 0.144543556, 0.193425276]
    (out / "mesh_manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.step, args.output)
