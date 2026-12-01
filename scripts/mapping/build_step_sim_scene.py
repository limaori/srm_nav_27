#!/usr/bin/env python3
"""Convert the official 2027 field STEP into Fortress geometry and a driving grid."""

import argparse
from collections import Counter
import hashlib
import json
import math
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
SCENES = {
    "rmuc_2027": {
        "sha256": "a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0",
        "rotation": np.eye(3),
        "translation_m": [13.999989, 6.377222, 1.850921],
        "deflection_mm": 3.0,
        # Inside the 4.2.1 starting hexagon, east of the base pedestal.
        "spawn": [3.825, 8.025],
        "additional_driving_seeds": [[23.325, 7.925]],
        "slope_aware_terrain": True,
        "goal": [8.025, 4.925],
    },
    "rmul_2027": {
        "sha256": "7d47c1b6a6a0253a732e46cb122bb84410b11d5134bcb5658104299db4a48ca4",
        "rotation": np.array([[-1, 0, 0], [0, 0, -1], [0, -1, 0]]),
        "translation_m": [6.3, 4.3, 0.0],
        "deflection_mm": 0.5,
        "spawn": [1.275, 4.425],
        "goal": [6.825, 2.825],
    },
}
# UC definitions with high-detail imported fixtures. Ramps, floor, arch
# openings and plain wall definitions retain their explicit triangulation.
UC_DETAIL = {7, 8, 9, 16, 17, 27, 31, 32, 55, 56, 64, 65}


def projection_parameters(args):
    # The offline converter also runs without a sourced ROS environment.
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
    # Weld at a sub-millimetre grid for connected pieces. Keep broad, thin
    # panels as well as closed bodies and drop only tiny detached islands.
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
    # QEM preserves every disconnected sheet, including imported engraving
    # and hardware surfaces. Cluster the remaining detail in metric cells.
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
    # Do not coarsen above 60 mm merely to reach a per-fixture target.
    return centers[merged].astype(np.float32)


def prepare_meshes(map_name, definitions):
    meshes = {}
    for key, (_, source) in definitions.items():
        number = int(key.rsplit(":", 1)[1])
        if map_name == "rmuc_2027" and number in UC_DETAIL:
            visual = compact_detail(source, 3500)
            collision = compact_detail(source, 1400)
        elif map_name == "rmuc_2027" and number == 54:
            # Keep this structural assembly at much higher resolution than
            # internal devices because it forms the driveable corner decks.
            visual = collision = compact_detail(source, 18000)
        elif map_name == "rmul_2027" and number == 3:
            # The standalone perimeter cap shell in this source is reversed.
            visual = collision = source[:, [0, 2, 1]]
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


def field_assets(map_name, output, meshes, instances, scene):
    world = ET.parse(SIMULATOR / "worlds/srm_empty.sdf").getroot()
    arena = world.find("world")
    arena.remove(arena.find("model[@name='ground_plane']"))
    # Fortress exposes the directional-light marker to the GPU lidar.
    # Its position does not affect lighting direction or intensity.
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
    if map_name == "rmul_2027":
        # The source has a detached 7–11 mm graphic layer over the continuous
        # z=0 floor. Its side faces catch rotating wheels in Fortress. Keep
        # the graphic visible and use the underlying deck for contact.
        z = placed[:, :, 2]
        overlay = (z.min(axis=1) >= 0.0065) & (z.max(axis=1) <= 0.012)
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


def import_scene(map_name, source, output, definitions, instances, projection, audit_grid=None):
    scene = SCENES[map_name]
    output.mkdir(parents=True, exist_ok=True)
    placed, mesh_counts = field_assets(
        map_name, output, prepare_meshes(map_name, definitions), instances, scene)
    map_dir = ROOT / "maps" / map_name
    config = yaml.safe_load((map_dir / f"{map_name}.yaml").read_text())
    resolution = float(config["resolution"])
    ox, oy, yaw = config["origin"]
    if yaw != 0:
        raise ValueError("the calibrated field maps require axis-aligned grid yaw")
    with Image.open(map_dir / config["image"]) as image:
        original = np.asarray(image.convert("L"))[::-1].copy()
    xy_origin = np.array([ox, oy])
    hits = vertical_hits(placed, original.shape, xy_origin, resolution)
    height = projection["vehicle_height_m"]
    max_slope = projection["max_slope_deg"]
    max_rise = projection["max_cell_rise_m"]
    radius = projection["clearance_radius_m"]
    elevation, overhead = supported_surface(hits, original.shape, height, max_slope)

    def cell(xy):
        return tuple(np.floor((xy - xy_origin) / resolution).astype(int)[::-1])

    start, target = cell(scene["spawn"]), cell(scene["goal"])
    seeds = [start, *(cell(xy) for xy in scene.get("additional_driving_seeds", []))]
    walls = block_wall_cells(placed, elevation, xy_origin, resolution, height, max_rise)
    free = reachable_surface(np.where(walls, np.nan, elevation), seeds, max_rise)
    clearance = grid_clearance(free, resolution)
    if audit_grid:
        np.savez_compressed(audit_grid, elevation=elevation, overhead=overhead,
                            free=free, clearance=clearance, original=original)
    if min(clearance[start], clearance[target]) < radius:
        raise ValueError(f"default spawn or goal has insufficient clearance: "
                         f"{clearance[start]:.3f} m, {clearance[target]:.3f} m")

    Image.fromarray(np.where(free[::-1], 254, 0).astype(np.uint8)).save(output / "navigation.pgm")
    config["image"] = "navigation.pgm"
    (output / "navigation.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    spawn, goal = (dict(x=x, y=y, yaw=0.0) for x, y in (scene["spawn"], scene["goal"]))
    sim = yaml.safe_load((SIMULATOR / "config/srm_sim.yaml").read_text())
    sim.update(world=map_name, world_sdf="world.sdf", navigation_map="navigation.yaml",
               map_to_odom=spawn, **projection["overrides"])
    if scene.get("slope_aware_terrain"):
        sim["terrain_max_ground_slope_deg"] = max_slope
    sim["robot"].update(**spawn, z=round(float(elevation[start]) + 0.002, 6))
    (output / "sim.yaml").write_text(yaml.safe_dump(sim, sort_keys=False))
    (output / "goals.json").write_text(json.dumps(
        {"frame_id": "map", "spawn": spawn, "goal": goal}, indent=2, sort_keys=True) + "\n")
    vertices = placed.reshape(-1, 3)
    solid = (255.0 - original) / 255.0 > config["occupied_thresh"]
    known_free = (255.0 - original) / 255.0 < config["free_thresh"]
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
            "legacy_occupied_now_free": int((solid & free).sum()),
            "legacy_free_now_occupied": int((known_free & ~free).sum()),
            "spawn_clearance_m": float(clearance[start]), "goal_clearance_m": float(clearance[target]),
            "spawn_floor_z_m": float(elevation[start]),
            "additional_driving_seeds": scene.get("additional_driving_seeds", []),
            "reachable_elevation_range_m": [float(elevation[free].min()), float(elevation[free].max())],
        },
    }
    (output / "scene_manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", choices=SCENES)
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--audit-grid", type=Path)
    parser.add_argument("--geometry", type=Path, help="robot geometry YAML, defaults to SRM27_SENTRY_GEOMETRY or COS")
    parser.add_argument("--vehicle-height", type=float, help="override the projected headroom in metres")
    parser.add_argument("--clearance-radius", type=float, help="override the required spawn/goal radius in metres")
    parser.add_argument("--max-slope-deg", type=float, help="override the maximum ground inclination in degrees")
    parser.add_argument("--max-cell-rise", type=float, help="override the maximum adjacent-cell rise in metres")
    args = parser.parse_args()
    try:
        projection = projection_parameters(args)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    with args.source.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != SCENES[args.map]["sha256"]:
            parser.error("STEP revision differs from the audited field assembly")
    output = args.output or ROOT / "maps" / args.map / "simulation"
    definitions, instances = read_assembly(args.source, SCENES[args.map]["deflection_mm"])
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".step-field-", dir=output.parent) as work:
        candidate = Path(work)
        import_scene(args.map, args.source, candidate, definitions, instances, projection, args.audit_grid)
        output.mkdir(exist_ok=True)
        # A failed import leaves the existing world and resources usable.
        for path in candidate.iterdir():
            path.replace(output / path.name)


if __name__ == "__main__":
    main()
