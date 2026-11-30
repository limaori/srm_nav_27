#!/usr/bin/env python3
"""Measure point-to-triangle residuals in the existing 2027 map frame."""

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import trimesh
import yaml

from verify_map_vs_pcd import read_pcd


def residual(values):
    return {
        "samples": len(values),
        "median_m": float(np.median(values)),
        "p95_m": float(np.quantile(values, 0.95)),
        "p99_m": float(np.quantile(values, 0.99)),
        "max_m": float(values.max()),
        "within_50_mm": float(np.mean(values <= 0.05)),
    }


def surface_distances(mesh, points):
    return np.concatenate([trimesh.proximity.closest_point(mesh, batch)[1]
                           for batch in np.array_split(points, 1 + len(points) // 192)])


def xyz(path):
    cloud = read_pcd(path)
    return np.column_stack([cloud[name] for name in "xyz"])


def ul_tunnel(mesh, scene):
    """Audit the actual collision surface and the navigation decision at its midpoint."""
    starts = np.array([[3.4, 7.75, 0.16], [3.4, 7.75, 0.26], [3.8, 7.75, -0.03]])
    directions = np.array([[1, 0, 0], [1, 0, 0], [0, 0, 1]])
    points, ids, _ = mesh.ray.intersects_location(starts, directions)
    in_roof = (points[:, 0] > 3.40) & (points[:, 0] < 4.20)
    lower_hits = int(((ids == 0) & in_roof).sum())
    upper_hits = sorted(points[(ids == 1) & in_roof, 0].tolist())
    levels = sorted(points[ids == 2, 2].tolist())
    nav = yaml.safe_load((scene / "navigation.yaml").read_text())
    xy = np.array([3.8, 7.75])
    col, row = np.floor((xy - nav["origin"][:2]) / nav["resolution"]).astype(int)
    with Image.open(scene / nav["image"]) as grid:
        center_blocked = grid.getpixel((col, grid.height - 1 - row)) == 0
    if lower_hits or len(upper_hits) != 2 or len(levels) != 3 or not center_blocked:
        raise ValueError("UL tunnel has lost the open lower aisle, solid roof or driving exclusion")
    return {"lower_horizontal_ray_hits": lower_hits, "roof_face_x_m": upper_hits,
            "surface_levels_m": levels, "geometric_headroom_m": levels[1] - levels[0],
            "sentry_grid_blocked": center_blocked}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("scene", type=Path)
    cli.add_argument("pcd_dir", type=Path)
    cli.add_argument("--scan", type=Path, help="map-frame sensor_scan.npy from check_step_field.py")
    cli.add_argument("--ul-feature-scan", type=Path, help="UL beam probe with truth on gimbal_yaw")
    cli.add_argument("--robot-geometry", type=Path, default=Path(__file__).resolve().parents[2] /
                     "src/simulation/srm27_robot_description/config/srm27_sentry_cos_geometry.yaml",
                     help="geometry YAML used when recording the UL beam probe")
    args = cli.parse_args()
    config = yaml.safe_load((args.scene / "sim.yaml").read_text())
    name = config["world"]
    mesh = trimesh.load(args.scene / "field_collision.stl", process=False)
    rng = np.random.default_rng(2027)
    cloud_paths = sorted(args.pcd_dir.glob(f"{name}*_mapframe.pcd"))
    if not cloud_paths:
        cli.error(f"no PCD files for {name} under {args.pcd_dir}")
    report = {"map": name, "pcd_to_collision": {}}
    if name == "rmul_2027":
        report["ul_tunnel_geometry"] = ul_tunnel(mesh, args.scene)
    for path in cloud_paths:
        points = xyz(path)
        sample = points[rng.choice(len(points), min(len(points), 10_000), replace=False)]
        report["pcd_to_collision"][path.name] = residual(surface_distances(mesh, sample))
    if args.scan:
        scan = np.load(args.scan)
        report["lidar_to_collision"] = residual(surface_distances(mesh, scan))
        full = xyz(args.pcd_dir / f"{name}_full_mapframe.pcd")
        report["lidar_to_prior_cloud"] = residual(cKDTree(full).query(scan)[0])
    if args.ul_feature_scan:
        if name != "rmul_2027":
            cli.error("--ul-feature-scan applies to the UL steel roof")
        probes = args.ul_feature_scan
        geometry = yaml.safe_load(args.robot_geometry.read_text())
        lidar = geometry["lidar"]
        chassis_top = geometry["chassis"]["center_z"] + geometry["chassis"]["length"] / 2
        yaw_origin = geometry.get("yaw_envelope", {}).get("origin_xyz", [0, 0, chassis_top])
        with np.load(probes / "trace.npz") as trace:
            robot_at = trace["positions"][-1]
            robot_rotation = Rotation.from_euler("xyz", trace["rotations"][-1])
        source = np.load(probes / "livox_lidar.npy")
        local = Rotation.from_euler("xyz", lidar["rpy"]).apply(source + [0, 0, lidar["scan_offset_z"]])
        local += np.asarray(lidar["xyz"]) - yaw_origin
        field = robot_rotation.apply(local) + robot_at
        # Steel plate extends 350 mm along X, over an 800 mm open aisle.
        bounds_min = np.array([3.615, 7.36, 0.245])
        bounds_max = np.array([3.985, 8.16, 0.276])
        beam = field[((field >= bounds_min) & (field <= bounds_max)).all(axis=1)]
        report["ul_beam_return"] = {
            "world_bounding_box_m": [bounds_min.tolist(), bounds_max.tolist()],
            "beam_points": len(beam),
            "nearest_beam_reobserved_z_m": float(beam[:, 2].min()) if len(beam) else None,
        }
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
