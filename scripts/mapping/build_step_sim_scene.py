#!/usr/bin/env python3
"""将官方 2027 场地 STEP 转换为 Gazebo Fortress 三维模型与二维通行栅格。"""

import argparse
from collections import Counter
import hashlib
import json
import math
import shutil
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

from fast_simplification import simplify
import numpy as np
from PIL import Image
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation
import yaml

from step_field_mesh import assembly_counts, read_assembly, triangles_and_normals, write_stl
from step_field_navigation import (
    block_wall_cells, grid_clearance, reachable_surface, supported_surface, vertical_hits)


ROOT = Path(__file__).resolve().parents[2]
SIMULATOR = ROOT / "src/simulation/srm27_gazebo_simulator"
def load_field(map_dir):
    path = map_dir / "step_scene.yaml"
    scene = yaml.safe_load(path.read_text(encoding="utf-8"))
    scene["rotation"] = np.asarray(scene["rotation"], dtype=float)
    return scene


def projection_parameters(args):
    # 离线转换工具在未 source ROS 环境的 Python 中也能直接运行。
    sys.path.insert(0, str(ROOT / "src/simulation/srm27_robot_description"))
    from srm27_robot_description import get_geometry_file, load_geometry

    path = Path(args.geometry or get_geometry_file())
    collision = load_geometry(path)["collision"]
    overrides = {
        "terrain_vehicle_height": args.vehicle_height,
        "navigation_clearance_radius": args.clearance_radius,
    }
    height = args.vehicle_height
    if height is None:
        height = collision.get("terrain_vehicle_height", collision.get("overall_height"))
    radius = args.clearance_radius if args.clearance_radius is not None else collision["envelope_radius"]
    values = {
        "vehicle_height_m": height,
        "clearance_radius_m": radius,
        "max_slope_deg": args.max_slope_deg if args.max_slope_deg is not None else collision.get("max_slope_deg", 25.0),
        "max_cell_rise_m": args.max_cell_rise if args.max_cell_rise is not None else collision.get("max_cell_rise", 0.033),
    }
    for name, value in values.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be a positive finite number, got {value!r}")
    if values["max_slope_deg"] >= 90:
        raise ValueError("max_slope_deg must be less than 90 degrees")
    values["geometry_file"] = path.name
    values["geometry_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    values["overrides"] = {k: v for k, v in overrides.items() if v is not None}
    return values


def compact_detail(triangles, budget):
    # 对连通部分在亚毫米网格上焊接顶点，保留宽大薄板和封闭实体，只丢弃极小的游离碎片。
    vertices, indices = np.unique(
        np.round(triangles.reshape(-1, 3), 2), axis=0, return_inverse=True)
    faces = indices.reshape(-1, 3).astype(np.int32)
    edges = faces[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
    graph = coo_matrix((np.ones(len(edges), dtype=bool), edges.T),
                       shape=(len(vertices), len(vertices)))
    count, component = connected_components(graph, directed=False)
    minimum, maximum = np.full((count, 3), np.inf), np.full((count, 3), -np.inf)
    np.minimum.at(minimum, component, vertices)
    np.maximum.at(maximum, component, vertices)
    large = (maximum - minimum).max(axis=1) >= 35.0
    faces = faces[large[component[faces[:, 0]]]]
    if len(faces) <= budget:
        return vertices[faces]
    points, reduced = simplify(vertices.astype(np.float64), faces, target_count=budget)
    if len(reduced) <= budget:
        return points[reduced].astype(np.float32)
    # QEM 会保留每一块不连通的薄片（含导入的刻字与五金面）；再按毫米体素聚类剩余细节。
    vertices, used = np.unique(reduced, return_inverse=True)
    points = points[vertices]
    reduced = used.reshape(-1, 3)
    for pitch in (5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0):
        cells, mapping, counts = np.unique(
            np.floor(points / pitch).astype(np.int32), axis=0,
            return_inverse=True, return_counts=True)
        centers = np.zeros((len(cells), 3))
        np.add.at(centers, mapping, points)
        centers /= counts[:, None]
        faces = mapping[reduced]
        keys = np.sort(faces, axis=1)
        keep = (keys[:, 0] != keys[:, 1]) & (keys[:, 1] != keys[:, 2])
        _, index = np.unique(keys[keep], axis=0, return_index=True)
        merged = faces[keep][index]
        if len(merged) <= budget:
            return centers[merged].astype(np.float32)
    # 不为了凑单件面数预算而将聚类尺度放大到 60 mm 以上。
    return centers[merged].astype(np.float32)


def prepare_meshes(definitions, settings):
    budgets = {number: (rule["visual_faces"], rule["collision_faces"])
               for rule in settings.get("simplifications", []) for number in rule["definitions"]}
    flipped = set(settings.get("flip_definitions", []))
    meshes = {}
    for key, (_, source) in definitions.items():
        number = int(key.rsplit(":", 1)[1])
        if number in flipped:
            source = source[:, [0, 2, 1]]
        if number in budgets:
            visual_limit, collision_limit = budgets[number]
            visual = compact_detail(source, visual_limit)
            collision = (visual if collision_limit == visual_limit
                         else compact_detail(source, collision_limit))
        else:
            visual = collision = source
        meshes[key] = (visual * 0.001, collision * 0.001)
    return meshes


def add_mesh(link, kind, name, uri, pose=None):
    node = ET.SubElement(link, kind, name=name)
    if pose is not None:
        ET.SubElement(node, "pose").text = " ".join(f"{value:.9g}" for value in pose)
    ET.SubElement(ET.SubElement(ET.SubElement(node, "geometry"), "mesh"), "uri").text = uri
    if kind == "visual":
        material = ET.SubElement(node, "material")
        ET.SubElement(material, "ambient").text = "0.48 0.49 0.52 1"
        ET.SubElement(material, "diffuse").text = "0.63 0.65 0.69 1"
    else:
        friction = ET.SubElement(ET.SubElement(ET.SubElement(node, "surface"), "friction"), "ode")
        ET.SubElement(friction, "mu").text = "0.8"
        ET.SubElement(friction, "mu2").text = "0.8"


def field_assets(output, meshes, instances, scene):
    world = ET.parse(SIMULATOR / "worlds/srm_empty.sdf").getroot()
    arena = world.find("world")
    arena.remove(arena.find("model[@name='ground_plane']"))
    # Fortress 会将方向光标记暴露给 GPU 雷达，将其移到高处，且位置不影响光照方向与强度。
    arena.find("light[@type='directional']/pose").text = "0 0 100 0 0 0"
    model = ET.SubElement(arena, "model", name="official_field")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="field")
    visual, collision = [], []
    counts = Counter(key for key, _, _ in instances)
    repeated = {}
    for index, (key, pose_rotation, pose_offset) in enumerate(instances):
        rotation = scene["rotation"] @ pose_rotation
        offset = scene["rotation"] @ (pose_offset * 0.001) + scene["translation_m"]
        visual_mesh, collision_mesh = meshes[key]
        collision.append(collision_mesh @ rotation.T + offset)
        if counts[key] == 1:
            visual.append(visual_mesh @ rotation.T + offset)
            continue
        if key not in repeated:
            path = f"part_{key.rsplit(':', 1)[1]}.stl"
            repeated[key] = (path, write_stl(output / path, visual_mesh))
        path, _ = repeated[key]
        add_mesh(link, "visual", f"visual_{index}", path,
                 np.r_[offset, Rotation.from_matrix(rotation).as_euler("xyz")])
    static_faces = write_stl(output / "field_visual.stl", np.concatenate(visual))
    add_mesh(link, "visual", "fixed_parts", "field_visual.stl")
    placed, _ = triangles_and_normals(np.concatenate(collision))
    collision_audit = {}
    band = scene.get("mesh", {}).get("floor_overlay_band_m")
    if band:
        lower, upper = band
        z = placed[:, :, 2]
        overlay = (z.min(axis=1) >= lower) & (z.max(axis=1) <= upper)
        collision_audit["removed_floor_overlay_triangles"] = int(overlay.sum())
        placed = placed[~overlay]
    collision_faces = write_stl(output / "field_collision.stl", placed)
    add_mesh(link, "collision", "field_physics", "field_collision.stl")
    ET.indent(world, space="  ")
    ET.ElementTree(world).write(output / "world.sdf", encoding="utf-8", xml_declaration=True)
    return placed, {
        "visual_unique_triangles": static_faces + sum(count for _, count in repeated.values()),
        "visual_instance_triangles": static_faces + sum(
            counts[key] * count for key, (_, count) in repeated.items()),
        "collision_triangles": collision_faces,
        "shared_visual_definitions": len(repeated),
        **collision_audit,
    }


def import_scene(map_name, source, output, definitions, instances, scene, projection, audit_grid=None):
    output.mkdir(parents=True, exist_ok=True)
    placed, mesh_counts = field_assets(
        output, prepare_meshes(definitions, scene.get("mesh", {})), instances, scene)
    config = dict(scene["grid"])
    columns, rows = config.pop("size_cells")
    shape = (rows, columns)
    resolution = float(config["resolution"])
    ox, oy, yaw = config["origin"]
    if yaw != 0:
        raise ValueError("官方场地投影要求栅格与坐标轴平行")
    xy_origin = np.array([ox, oy])
    hits = vertical_hits(placed, shape, xy_origin, resolution)
    height = projection["vehicle_height_m"]
    max_slope = projection["max_slope_deg"]
    max_rise = projection["max_cell_rise_m"]
    radius = projection["clearance_radius_m"]
    elevation, overhead = supported_surface(hits, shape, height, max_slope)

    def cell(xy):
        return tuple(np.floor((xy - xy_origin) / resolution).astype(int)[::-1])

    start, target = cell(scene["spawn"]), cell(scene["goal"])
    seeds = [start, *(cell(xy) for xy in scene.get("additional_driving_seeds", []))]
    walls = block_wall_cells(placed, elevation, xy_origin, resolution, height, max_rise)
    free = reachable_surface(np.where(walls, np.nan, elevation), seeds, max_rise)
    clearance = grid_clearance(free, resolution)
    if audit_grid:
        np.savez_compressed(audit_grid, elevation=elevation, overhead=overhead,
                            free=free, clearance=clearance)
    if min(clearance[start], clearance[target]) < radius:
        raise ValueError(f"default spawn or goal has insufficient clearance: "
                         f"{clearance[start]:.3f} m, {clearance[target]:.3f} m")

    Image.fromarray(np.where(free[::-1], 254, 0).astype(np.uint8)).save(output / "navigation.pgm")
    write_map_yaml(output / "navigation.yaml", "navigation.pgm", config)
    spawn, goal = (dict(x=x, y=y, yaw=0.0) for x, y in (scene["spawn"], scene["goal"]))
    goals = {"frame_id": "map", "spawn": spawn, "goal": goal}
    if waypoints := scene.get("waypoints"):
        for name, xy in waypoints.items():
            if clearance[cell(xy)] < radius:
                raise ValueError(f"waypoint {name} has insufficient clearance")
            x, y = xy
            goals[name] = dict(x=x, y=y, yaw=0.0)
    sim = yaml.safe_load((SIMULATOR / "config/srm_sim.yaml").read_text())
    sim.pop("legacy_world", None)
    sim.update(world=map_name, world_sdf="world.sdf", navigation_map="navigation.yaml")
    if bundle := scene.get("zloc_bundle"):
        sim["zloc_bundle"] = bundle
    sim.update(trajectory_source=scene.get("trajectory_source", "topic"),
               map_to_odom=spawn, **projection["overrides"])
    sim["terrain_vehicle_height"] = height
    if passages := scene.get("passage_model"):
        sim["passage_model"] = passages
        sim["passage_surfaces"] = scene["passage_surfaces"]
        if "passage_static_half_width" in scene:
            sim["passage_static_half_width"] = scene["passage_static_half_width"]
    sim["terrain_max_ground_slope_deg"] = max_slope
    sim["robot"].update(**spawn, z=round(float(elevation[start]) + 0.002, 6))
    (output / "sim.yaml").write_text(yaml.safe_dump(sim, sort_keys=False))
    (output / "goals.json").write_text(json.dumps(goals, indent=2, sort_keys=True) + "\n")
    vertices = placed.reshape(-1, 3)
    manifest = {
        "source": source.name, "source_sha256": scene["sha256"],
        "map_image": "navigation.pgm",
        "map_image_sha256": hashlib.sha256((output / "navigation.pgm").read_bytes()).hexdigest(),
        "resolution_m": resolution, "size_cells": list(reversed(free.shape)),
        "occupied_cells": int((~free).sum()), "unknown_cells": 0,
        "cad_rotation": scene["rotation"].tolist(), "cad_translation_m": scene["translation_m"],
        "linear_deflection_mm": scene["deflection_mm"],
        "collision_bounds_m": [vertices.min(0).tolist(), vertices.max(0).tolist()],
        "instances": len(instances), "definitions": len(definitions),
        "source_triangles": sum(len(definitions[key][1]) for key, _, _ in instances),
        "stl_bytes": sum(path.stat().st_size for path in output.glob("*.stl")),
        "definitions_audit": assembly_counts(definitions, instances), **mesh_counts,
        "navigation": {
            "resolution_m": resolution, **projection,
            "free_cells": int(free.sum()),
            "wall_projection_cells": int(walls.sum()),
            "spawn_clearance_m": float(clearance[start]), "goal_clearance_m": float(clearance[target]),
            "spawn_floor_z_m": float(elevation[start]),
            "additional_driving_seeds": scene.get("additional_driving_seeds", []),
            "reachable_elevation_range_m": [float(elevation[free].min()), float(elevation[free].max())],
        },
    }
    if scene.get("audit"):
        manifest["audit"] = scene["audit"]
    (output / "scene_manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n")


def write_map_yaml(path, image, metadata):
    path.write_text(yaml.safe_dump({"image": image, **metadata}, sort_keys=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", choices=sorted(path.parent.name for path in (ROOT / "maps").glob("*/step_scene.yaml")))
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--audit-grid", type=Path)
    parser.add_argument("--geometry", type=Path, help="车模几何 YAML，默认取 SRM27_SENTRY_GEOMETRY 或 COS")
    parser.add_argument("--vehicle-height", type=float, help="覆盖投影净高（米）")
    parser.add_argument("--clearance-radius", type=float, help="覆盖出生点与目标点所需半径（米）")
    parser.add_argument("--max-slope-deg", type=float, help="覆盖最大地面坡度（度）")
    parser.add_argument("--max-cell-rise", type=float, help="覆盖最大相邻栅格高差（米）")
    args = parser.parse_args()
    map_dir = ROOT / "maps" / args.map
    try:
        scene = load_field(map_dir)
        projection = projection_parameters(args)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    with args.source.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != scene["sha256"]:
            parser.error("STEP 文件与已审计场地版本的哈希不符")
    canonical = map_dir / "simulation"
    output = (args.output or canonical).resolve()
    definitions, instances = read_assembly(args.source, scene["deflection_mm"])
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".step-field-", dir=output.parent) as work:
        candidate = Path(work)
        import_scene(args.map, args.source, candidate, definitions, instances, scene,
                     projection, args.audit_grid)
        baseline = candidate / "baseline"
        if output == canonical:
            baseline.mkdir()
            image = f"{args.map}.pgm"
            shutil.copyfile(candidate / "navigation.pgm", baseline / image)
            metadata = yaml.safe_load((candidate / "navigation.yaml").read_text())
            metadata.pop("image")
            write_map_yaml(baseline / f"{args.map}.yaml", image, metadata)
        output.mkdir(exist_ok=True)
        # 导入失败时不覆盖现有场地的 world 与资源文件。
        for path in candidate.iterdir():
            if path != baseline:
                path.replace(output / path.name)
        if baseline.is_dir():
            for path in baseline.iterdir():
                path.replace(map_dir / path.name)


if __name__ == "__main__":
    main()
