#!/usr/bin/env python3
"""Rebuild the slalom navigation grid from its unchanged SDF collision geometry.

The map covers [0, 10] x [-1, 7] metres. Every cell intersecting a collider is
occupied. Free space outside the room is closed by selecting the component
containing the scene's spawn. Parent model/link frames must remain identity.
"""

import argparse
import math
from pathlib import Path
from typing import NamedTuple
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy.ndimage import label
import yaml


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "maps/rmul_slalom/simulation"
ORIGIN = (0.0, -1.0)
SIZE = (10.0, 8.0)
RESOLUTION = 0.008


class Collider(NamedTuple):
    name: str
    kind: str
    center: tuple
    yaw: float
    half_size: tuple
    radius: float


def read_pose(element):
    pose = element.find("pose")
    if pose is not None and pose.get("relative_to"):
        raise ValueError("Named SDF pose frames require explicit transform support")
    values = tuple(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError("Expected six finite SDF pose coordinates")
    return values


def load_colliders(path):
    world = ET.parse(path).getroot().find("world")
    if world is None or world.findall(".//include") or world.findall("model/model"):
        raise ValueError("Expected a self-contained slalom world without nested models")
    colliders = []
    for model in world.findall("model"):
        for parent in [model, *model.findall("link")]:
            if any(abs(value) > 1e-12 for value in read_pose(parent)):
                raise ValueError("Slalom model and link poses must be identity")
        for collision in model.findall("link/collision"):
            x, y, _, roll, pitch, yaw = read_pose(collision)
            if abs(roll) > 1e-12 or abs(pitch) > 1e-12:
                raise ValueError("Slalom colliders must be upright")
            geometry = collision.find("geometry")
            if geometry is None or len(geometry) != 1:
                raise ValueError("Expected one primitive per collider")
            primitive = geometry[0]
            name = collision.get("name", "unnamed")
            if primitive.tag == "plane" and model.get("name") == "ground_plane":
                # The horizontal ground supports the robot and is traversable.
                normal = tuple(map(float, primitive.findtext("normal", "").split()))
                if normal != (0.0, 0.0, 1.0):
                    raise ValueError("Expected a horizontal ground plane")
                continue
            if primitive.tag == "box":
                size = tuple(map(float, primitive.findtext("size", "").split()))
                if len(size) != 3 or not all(math.isfinite(v) and v > 0 for v in size):
                    raise ValueError("Invalid box dimensions")
                collider = Collider(name, "box", (x, y), yaw,
                                    (size[0] / 2, size[1] / 2), 0.0)
            elif primitive.tag == "cylinder":
                radius = float(primitive.findtext("radius", "nan"))
                length = float(primitive.findtext("length", "nan"))
                if not all(math.isfinite(v) and v > 0 for v in (radius, length)):
                    raise ValueError("Invalid cylinder dimensions")
                collider = Collider(name, "cylinder", (x, y), yaw, (0.0, 0.0), radius)
            else:
                raise ValueError(f"Unsupported slalom collider {primitive.tag}")
            colliders.append(collider)
    if not colliders:
        raise ValueError("The world contains no planar obstacles")
    return colliders


def rasterize(colliders, resolution=RESOLUTION, origin=ORIGIN, size=SIZE, spawn=(2.0, 1.5)):
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Resolution must be positive and finite")
    width, height = (round(value / resolution) for value in size)
    if min(width, height) <= 0:
        raise ValueError("Map dimensions must be positive")
    if any(abs(cells * resolution - value) > 1e-9
           for cells, value in zip((width, height), size)):
        raise ValueError("Map dimensions must be multiples of the resolution")
    ox, oy = origin
    occupied = np.zeros((height, width), dtype=bool)
    half = resolution / 2
    for collider in colliders:
        cx, cy = collider.center
        c, s = math.cos(collider.yaw), math.sin(collider.yaw)
        hx, hy = collider.half_size
        if collider.kind == "cylinder":
            bx = by = collider.radius
        else:
            bx, by = abs(c) * hx + abs(s) * hy, abs(s) * hx + abs(c) * hy
        if (cx - bx < ox or cy - by < oy
                or cx + bx > ox + size[0] or cy + by > oy + size[1]):
            raise ValueError(f"Collider {collider.name} exceeds map bounds")
        ix0, ix1 = math.floor((cx - bx - ox) / resolution), math.ceil((cx + bx - ox) / resolution)
        iy0, iy1 = math.floor((cy - by - oy) / resolution), math.ceil((cy + by - oy) / resolution)
        xx, yy = np.meshgrid(
            ox + (np.arange(ix0, ix1) + 0.5) * resolution - cx,
            oy + (np.arange(iy0, iy1) + 0.5) * resolution - cy)
        if collider.kind == "cylinder":
            hit = (np.maximum(0, np.abs(xx) - half) ** 2
                   + np.maximum(0, np.abs(yy) - half) ** 2 <= collider.radius ** 2)
        else:
            # Separating axis test between the rotated box and square grid cell.
            hit = ((np.abs(xx) <= bx + half) & (np.abs(yy) <= by + half)
                   & (np.abs(c * xx + s * yy) <= hx + half * (abs(c) + abs(s)))
                   & (np.abs(-s * xx + c * yy) <= hy + half * (abs(c) + abs(s))))
        occupied[iy0:iy1, ix0:ix1] |= hit
    sx, sy = (math.floor((value - offset) / resolution)
              for value, offset in zip(spawn, origin))
    if not 0 <= sx < width or not 0 <= sy < height or occupied[sy, sx]:
        raise ValueError("Spawn must be inside a free map cell")
    regions, _ = label(~occupied)
    occupied |= regions != regions[sy, sx]
    return occupied


def write_map(occupied, output, resolution=RESOLUTION, origin=ORIGIN):
    output = Path(output)
    image = output.with_suffix(".pgm")
    Image.fromarray(np.where(occupied, 0, 254).astype("uint8")[::-1]).save(image)
    metadata = dict(image=image.name, resolution=resolution, origin=[*origin, 0.0],
                    mode="trinary", negate=0, occupied_thresh=0.65, free_thresh=0.196)
    output.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, default=SCENE / "world.sdf")
    parser.add_argument("--output", type=Path, default=SCENE / "navigation_8mm.yaml")
    parser.add_argument("--resolution", type=float, default=RESOLUTION)
    args = parser.parse_args()
    scene = yaml.safe_load((args.world.parent / "sim.yaml").read_text())
    spawn = tuple(scene["robot"][axis] for axis in ("x", "y"))
    colliders = load_colliders(args.world)
    occupied = rasterize(colliders, resolution=args.resolution, spawn=spawn)
    write_map(occupied, args.output, resolution=args.resolution)
    print(f"Generated {args.output} from {len(colliders)} unchanged colliders")


if __name__ == "__main__":
    main()
