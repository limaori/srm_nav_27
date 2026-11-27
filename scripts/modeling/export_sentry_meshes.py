#!/usr/bin/env python3
"""Export the retained exterior of the soyo STEP assembly as link-local binary STL."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct

from fast_simplification import simplify
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
import yaml


DESCRIPTION = Path(__file__).resolve().parents[2] / "src/simulation/srm27_robot_description"
# STEP +Y points down. The chassis front in this assembly is -Z.
CAD_TO_ROS = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]])
MAX_TRIANGLES = 120_000
MAX_BYTES = 15_000_000
DECIMATION_TARGETS = {"chassis": 36_000, "gimbal_yaw": 30_000}


def label_name(label):
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString()
    return ""


def selected_shapes(step, selections):
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(False)
    reader.SetLayerMode(False)
    reader.SetPropsMode(False)
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    if reader.ReadFile(str(step)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"could not load STEP assembly {step}")
    roots = TDF_LabelSequence()
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    tool.GetFreeShapes(roots)
    if roots.Length() != 1 or label_name(roots.Value(1)) != "soyo":
        raise ValueError("the part selections require one STEP root named soyo")

    prefixes = {path[:n] for path in selections for n in range(len(path) + 1)}
    selected = {}

    def visit(label, parent_location, path):
        location = parent_location
        ref = TDF_Label()
        if tool.GetReferredShape_s(label, ref):
            location = parent_location.Multiplied(tool.GetLocation_s(label))
        else:
            ref = label

        if path in selections:
            shape = tool.GetShape_s(ref)
            if shape.IsNull() or not tool.IsSimpleShape_s(ref):
                raise ValueError(f"expected a leaf shape at {path}")
            selected[path] = (shape.Moved(location), location, label_name(ref))
            return
        children = TDF_LabelSequence()
        tool.GetComponents_s(ref, children)
        for index in range(1, children.Length() + 1):
            child = children.Value(index)
            child_path = (*path, child.Tag())
            if child_path in prefixes:
                visit(child, location, child_path)

    visit(roots.Value(1), TopLoc_Location(), ())
    missing = selections - selected.keys()
    if missing:
        raise ValueError(f"STEP assembly differs from the part selection: {sorted(missing)}")
    return doc, selected


def tessellate(shape, deflection):
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, deflection, False, 0.45, False)
    blocks = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        explorer.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None or mesh.NbTriangles() == 0:
            continue
        transform = location.Transformation()
        vertices = np.asarray([
            mesh.Node(i).Transformed(transform).Coord() for i in range(1, mesh.NbNodes() + 1)
        ])
        indices = np.asarray([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)]) - 1
        if face.Orientation() == TopAbs_REVERSED:
            indices = indices[:, [0, 2, 1]]
        blocks.append(vertices[indices])
    if not blocks:
        raise ValueError("a retained CAD part produced no triangles")
    return np.concatenate(blocks)


def placement(location):
    trsf = location.Transformation()
    rotation = np.array([[trsf.Value(i, j) for j in range(1, 4)] for i in range(1, 4)])
    return rotation, np.asarray(trsf.TranslationPart().Coord())


def wheel_mesh(tire, hub, location, angle, wheel):
    rotation, origin = placement(location)
    axis = CAD_TO_ROS @ rotation[:, 2]
    target = np.array([math.cos(angle), math.sin(angle), 0])
    up = np.array([0, 0, 1])
    source_frame = np.column_stack((axis, np.cross(up, axis), up))
    # Shift the tire midpoint onto the existing spinning joint, and match its contact radius.
    tire_local = ((tire - origin) @ CAD_TO_ROS.T) @ source_frame
    axial_min, axial_max = tire_local[:, :, 0].min(), tire_local[:, :, 0].max()
    points = ((np.concatenate((tire, hub)) - origin) @ CAD_TO_ROS.T) @ source_frame
    points[:, :, 0] -= (axial_min + axial_max) / 2
    points *= [wheel["width"] / (axial_max - axial_min), wheel["radius"] / 64, wheel["radius"] / 64]
    if axis @ target < 0:
        target = -target
    target_frame = np.column_stack((target, np.cross(up, target), up))
    return points @ target_frame.T


def geometry_meshes(parts, specs, geometry, deflection):
    tessellated = {path: tessellate(shape, deflection) for path, (shape, _, _) in parts.items()}
    meshes = {}
    wheel = geometry["wheel"]
    xy_scale = abs(wheel["positions"]["front_left"][0]) / 0.20775
    chassis = geometry["chassis"]
    gimbal_base_z = chassis["center_z"] + chassis["length"] / 2
    sensor_rotation, sensor_origin = placement(parts[specs["lidar"][0]][1])

    for name, paths in specs.items():
        points = np.concatenate([tessellated[path] for path in paths])
        if name in ("chassis", "gimbal_yaw"):
            points = (points @ CAD_TO_ROS.T) * [xy_scale / 1000, xy_scale / 1000, 0.001]
            # Preserve the CAD deck join while the existing yaw pivot remains in its TF frame.
            points[:, :, 2] += 0.000345
            if name == "gimbal_yaw":
                points[:, :, 2] -= gimbal_base_z
        else:
            # The CAD sensor is flat. Express its housing and support in the calibrated sensor frame,
            # with the aperture below the existing Gazebo ray origin (+30 mm).
            points = ((points - sensor_origin) @ sensor_rotation)[:, :, [2, 0, 1]] / 1000
            points[:, :, 2] -= 0.010
        meshes[name] = points
    return meshes, tessellated


def stl_data(name, triangles):
    budget = DECIMATION_TARGETS.get(name, 8_000)
    if len(triangles) > budget:
        # Weld shared STEP-face vertices before quadric decimation.
        vertices, index = np.unique(triangles.reshape(-1, 3).round(6), axis=0, return_inverse=True)
        faces = index.reshape(-1, 3)
        faces = faces[np.all(faces != np.roll(faces, 1, axis=1), axis=1)]
        if len(faces) > budget:
            vertices, faces = simplify(vertices, faces, target_count=budget)
        triangles = vertices[faces]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    area = np.linalg.norm(normals, axis=1)
    keep = area > 1e-12
    normals = normals[keep] / area[keep, None]
    triangles = triangles[keep]
    if not len(triangles) or not np.isfinite(triangles).all():
        raise ValueError(f"{name}: empty or non-finite mesh")
    records = np.zeros(len(triangles), dtype=[("vectors", "<f4", (12,)), ("attribute", "<u2")])
    records["vectors"] = np.column_stack((normals, triangles.reshape(-1, 9)))
    header = f"SRM27 {name} (metres, link frame)".encode()
    return header.ljust(80, b"\0") + struct.pack("<I", len(records)) + records.tobytes(), triangles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--output", type=Path, default=DESCRIPTION / "meshes/sentry")
    args = parser.parse_args()
    specs = yaml.safe_load(Path(__file__).with_name("sentry_mesh_parts.yaml").read_text())
    wheels = specs.pop("wheels")
    specs = {name: [tuple(path) for path in paths] for name, paths in specs.items()}
    wheel_paths = {name: [(1, tag, 2, 1, i) for i in (5, 9)] for name, (tag, _) in wheels.items()}
    selections = {path for paths in (*specs.values(), *wheel_paths.values()) for path in paths}
    geometry = yaml.safe_load((DESCRIPTION / "config/srm27_sentry_geometry.yaml").read_text())
    print(f"Reading {args.step.name} with OpenCASCADE", flush=True)
    document, parts = selected_shapes(args.step, selections)
    for paths in wheel_paths.values():
        if "胎皮" not in parts[paths[0]][2] or "轮毂" not in parts[paths[1]][2]:
            raise ValueError("wheel occurrence does not contain the expected tire and hub")

    deflection = 0.6
    meshes, tessellated = geometry_meshes(parts, specs, geometry, deflection)
    for name, (tire, hub) in wheel_paths.items():
        meshes[f"wheel_{name}"] = wheel_mesh(
            tessellated[tire], tessellated[hub], parts[tire][1],
            math.radians(wheels[name][1]), geometry["wheel"],
        )
    exported = {name: stl_data(name, triangles) for name, triangles in meshes.items()}
    total_triangles = sum(len(triangles) for _, triangles in exported.values())
    total_bytes = sum(len(data) for data, _ in exported.values())
    if total_triangles > MAX_TRIANGLES or total_bytes > MAX_BYTES:
        raise ValueError("retained CAD geometry exceeds the triangle or byte budget")

    digest = hashlib.sha256()
    with args.step.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    manifest = {
        "source_sha256": digest.hexdigest(), "source_root": "soyo",
        "retained_leaf_occurrences": len(parts), "tessellation_deflection_mm": deflection,
        "triangles": total_triangles, "bytes": total_bytes, "meshes": {},
    }
    args.output.mkdir(parents=True, exist_ok=True)
    for name, (data, triangles) in exported.items():
        (args.output / f"{name}.stl").write_bytes(data)
        manifest["meshes"][f"{name}.stl"] = {
            "triangles": len(triangles), "bytes": len(data),
            "triangles_before_cleanup": len(meshes[name]),
            "min_xyz_m": triangles.min(axis=(0, 1)).round(6).tolist(),
            "max_xyz_m": triangles.max(axis=(0, 1)).round(6).tolist(),
        }
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    print(f"{len(exported)} meshes, {total_triangles} triangles, {total_bytes} bytes")
    # Keep the XCAF document alive until all selected occurrences have been tessellated.
    del document


if __name__ == "__main__":
    main()
