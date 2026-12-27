#!/usr/bin/env python3
"""在现有 2027 地图坐标系下测量点云到三角网格的表面残差。"""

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


def tunnel_geometry(mesh, scene, roof, vehicle_height):
    """核验横梁真实碰撞表面及其正下方中点的通行判定。"""
    x, y = roof["center_xy_m"]
    x_min, x_max = roof["probe_x_range_m"]
    lower, upper, floor = roof["probe_z_m"]
    starts = np.array([[x_min, y, lower], [x_min, y, upper], [x, y, floor]])
    directions = np.array([[1, 0, 0], [1, 0, 0], [0, 0, 1]])
    points, ids, _ = mesh.ray.intersects_location(starts, directions)
    in_roof = (points[:, 0] > x_min) & (points[:, 0] < x_max)
    lower_hits = int(((ids == 0) & in_roof).sum())
    upper_hits = sorted(points[(ids == 1) & in_roof, 0].tolist())
    levels = sorted(points[ids == 2, 2].tolist())
    nav = yaml.safe_load((scene / "navigation.yaml").read_text())
    xy = np.array([x, y])
    col, row = np.floor((xy - nav["origin"][:2]) / nav["resolution"]).astype(int)
    with Image.open(scene / nav["image"]) as grid:
        center_blocked = grid.getpixel((col, grid.height - 1 - row)) == 0
    if lower_hits or len(upper_hits) != 2 or len(levels) != 3:
        raise ValueError("横梁通道的实体或下方空腔不符合场地标定")
    headroom = levels[1] - levels[0]
    if center_blocked != (headroom < vehicle_height):
        raise ValueError("横梁中点的通行图与实测净高及投影车高不符")
    return {"lower_horizontal_ray_hits": lower_hits, "roof_face_x_m": upper_hits,
            "surface_levels_m": levels, "geometric_headroom_m": headroom,
            "sentry_grid_blocked": center_blocked}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("scene", type=Path)
    cli.add_argument("pcd_dir", type=Path)
    cli.add_argument("--scan", type=Path, help="check_step_field.py 采集的 map 坐标系 sensor_scan.npy")
    cli.add_argument("--ul-feature-scan", type=Path, help="横梁探针输出目录，真值基准为 gimbal_yaw")
    cli.add_argument("--robot-geometry", type=Path, default=Path(__file__).resolve().parents[2] /
                     "src/simulation/srm27_robot_description/config/srm27_sentry_cos_geometry.yaml",
                     help="录制横梁探针时的机器人几何 YAML")
    args = cli.parse_args()
    config = yaml.safe_load((args.scene / "sim.yaml").read_text())
    name = config["world"]
    mesh = trimesh.load(args.scene / "field_collision.stl", process=False)
    rng = np.random.default_rng(2027)
    cloud_paths = sorted(args.pcd_dir.glob(f"{name}*_mapframe.pcd"))
    if not cloud_paths:
        cli.error(f"在 {args.pcd_dir} 找不到 {name} 对应的 PCD")
    report = {"map": name, "pcd_to_collision": {}}
    manifest = json.loads((args.scene / "scene_manifest.json").read_text())
    roof = manifest.get("audit", {}).get("roof")
    if roof:
        report["ul_tunnel_geometry"] = tunnel_geometry(
            mesh, args.scene, roof, manifest["navigation"]["vehicle_height_m"])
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
        if not roof:
            cli.error("--ul-feature-scan 需要场地清单中记录横梁标定")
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
        # 钢板沿 X 向宽 350 mm，横跨在 800 mm 宽的通道上方。
        bounds_min, bounds_max = np.asarray(roof["beam_bounds_m"])
        beam = field[((field >= bounds_min) & (field <= bounds_max)).all(axis=1)]
        report["ul_beam_return"] = {
            "world_bounding_box_m": [bounds_min.tolist(), bounds_max.tolist()],
            "beam_points": len(beam),
            "nearest_beam_reobserved_z_m": float(beam[:, 2].min()) if len(beam) else None,
        }
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
