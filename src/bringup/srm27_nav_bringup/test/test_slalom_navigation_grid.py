#!/usr/bin/env python3
"""Keep the finer slalom grid reproducible and conservative around the SDF."""

import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml


ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "scripts/mapping"))
from rasterize_slalom_world import (  # noqa: E402
    Collider, ORIGIN, RESOLUTION, SCENE, load_colliders, rasterize, write_map,
)


class SlalomNavigationGridTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.colliders = load_colliders(SCENE / "world.sdf")
        cls.occupied = rasterize(cls.colliders)

    def test_committed_grid_matches_world_generation(self):
        with TemporaryDirectory() as directory:
            output = Path(directory) / "navigation_8mm.yaml"
            write_map(self.occupied, output)
            for suffix in (".yaml", ".pgm"):
                self.assertEqual(output.with_suffix(suffix).read_bytes(),
                                 (SCENE / output.with_suffix(suffix).name).read_bytes())
        meta = yaml.safe_load((SCENE / "navigation_8mm.yaml").read_text())
        self.assertEqual(meta["resolution"], 0.008)
        self.assertEqual(meta["origin"], [0.0, -1.0, 0.0])
        with Image.open(SCENE / meta["image"]) as image:
            self.assertEqual(image.size, (1250, 1000))

    def test_every_collider_footprint_remains_occupied(self):
        self.assertEqual(sum(c.kind == "cylinder" for c in self.colliders), 4)
        for collider in self.colliders:
            if collider.kind == "box":
                hx, hy = collider.half_size
                points = [(x * hx, y * hy) for x in np.linspace(-0.99, 0.99, 9)
                          for y in np.linspace(-0.99, 0.99, 9)]
            else:
                points = [(r * collider.radius * math.cos(a), r * collider.radius * math.sin(a))
                          for r in (0.0, 0.5, 0.99) for a in np.linspace(0, 2 * math.pi, 33)]
            c, s = math.cos(collider.yaw), math.sin(collider.yaw)
            for x, y in points:
                wx, wy = collider.center[0] + c * x - s * y, collider.center[1] + s * x + c * y
                ix, iy = math.floor((wx - ORIGIN[0]) / RESOLUTION), math.floor((wy - ORIGIN[1]) / RESOLUTION)
                self.assertTrue(self.occupied[iy, ix], collider.name)

    def test_partial_circle_cell_is_occupied(self):
        collider = Collider("post", "cylinder", (0.4, 0.4), 0.0, (0.0, 0.0), 0.06)
        grid = rasterize([collider], resolution=0.1, origin=(0.0, 0.0),
                         size=(1.0, 1.0), spawn=(0.05, 0.05))
        self.assertGreater(math.hypot(0.35 - 0.4, 0.35 - 0.4), collider.radius)
        self.assertTrue(grid[3, 3])
        self.assertFalse(grid[2, 2])

    def test_post_to_wall_gap_covers_body_and_twenty_mm(self):
        clearance = distance_transform_edt(~self.occupied) * RESOLUTION
        clearance -= math.sqrt(2) * RESOLUTION / 2
        row = int((4.0 - ORIGIN[1]) / RESOLUTION)
        left, right = int(8.3 / RESOLUTION), int(8.7 / RESOLUTION)
        self.assertGreater(float(clearance[row, left:right].max()), 0.433 + 0.020)

    def test_moved_parent_frames_require_explicit_support(self):
        tree = ET.parse(SCENE / "world.sdf")
        model = tree.find("world/model[@name='rmul_slalom']")
        ET.SubElement(model, "pose").text = "1 0 0 0 0 0"
        with TemporaryDirectory() as directory:
            path = Path(directory) / "world.sdf"
            tree.write(path)
            with self.assertRaisesRegex(ValueError, "identity"):
                load_colliders(path)

    def test_invalid_map_or_spawn_fails(self):
        with self.assertRaisesRegex(ValueError, "Spawn"):
            rasterize(self.colliders, spawn=(8.0, 2.0))
        with self.assertRaisesRegex(ValueError, "bounds"):
            rasterize(self.colliders, size=(8.0, 8.0))


if __name__ == "__main__":
    unittest.main()
