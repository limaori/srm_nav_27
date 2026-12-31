"""官方 STEP 导航通行面投影回归测试。"""

from argparse import Namespace
import hashlib
from importlib.util import find_spec
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/mapping"))

converter_available = all(find_spec(name) is not None for name in ("OCP", "fast_simplification"))
if converter_available:
    from build_step_sim_scene import projection_parameters
    from step_field_navigation import block_wall_cells, reachable_surface, supported_surface


@unittest.skipUnless(converter_available, "requires the STEP converter dependencies")
class StepFieldProjectionTest(unittest.TestCase):
    def test_inclined_seam_does_not_block_but_vertical_step_does(self):
        seam = np.array([[[0, 0.025, 0.0], [1, 0.025, 0.4], [1, 0.025, 0.405]]])
        floor = (np.arange(20)[None, :] + 0.5) * 0.05 * 0.4
        self.assertFalse(block_wall_cells(seam, floor, np.zeros(2), 0.05, 0.39, 0.033).any())
        step = np.array([[[0.5, 0.0, 0.0], [0.5, 0.05, 0.2], [0.5, 0.05, 0.0]]])
        self.assertTrue(block_wall_cells(step, np.zeros_like(floor), np.zeros(2), 0.05, 0.39, 0.033).any())
        free = reachable_surface(np.array([[0.0, 0.019, 0.219]]), [(0, 0)], 0.033)
        np.testing.assert_array_equal(free, [[True, True, False]])

    def test_headroom_and_slope_use_requested_profile(self):
        hits = np.array([[0, 0.0, 1.0], [0, 0.2495, -1.0],
                         [1, 0.0, math.cos(math.radians(23))]])
        tall, overhead = supported_surface(hits, (1, 2), 0.39, 22)
        low, low_overhead = supported_surface(hits, (1, 2), 0.20, 25)
        self.assertTrue(np.isnan(tall).all())
        np.testing.assert_array_equal(low, [[0.0, 0.0]])
        self.assertAlmostEqual(overhead[0, 0], 0.2495)
        self.assertAlmostEqual(low_overhead[0, 0], overhead[0, 0])

    def test_projection_defaults_to_active_geometry_and_tracks_overrides(self):
        legacy = (ROOT / "src/simulation/srm27_robot_description/config/"
                  "srm27_sentry_geometry.yaml")
        args = Namespace(geometry=None, vehicle_height=None, clearance_radius=None,
                         max_slope_deg=None, max_cell_rise=None)
        cos = legacy.with_name("srm27_sentry_cos_geometry.yaml")
        for geometry in (legacy, cos):
            with self.subTest(geometry=geometry.name), patch.dict("os.environ", {
                    "SRM27_ROBOT_MODEL": "", "SRM27_SENTRY_GEOMETRY": str(geometry)}):
                params = projection_parameters(args)
                collision = yaml.safe_load(geometry.read_text())["collision"]
                self.assertEqual(params["vehicle_height_m"], collision["terrain_vehicle_height"])
                self.assertEqual(params["clearance_radius_m"], collision["envelope_radius"])
                self.assertEqual(params["geometry_file"], geometry.name)
                self.assertEqual(params["geometry_sha256"], hashlib.sha256(geometry.read_bytes()).hexdigest())
                self.assertEqual(params["overrides"], {})

        args.geometry = legacy
        args.vehicle_height = 0.20
        args.clearance_radius = 0.32
        args.max_slope_deg = 26.0
        args.max_cell_rise = 0.04
        params = projection_parameters(args)
        self.assertEqual(params["overrides"], {"terrain_vehicle_height": 0.20,
                                               "navigation_clearance_radius": 0.32})
        self.assertEqual(params["max_slope_deg"], 26.0)
        self.assertEqual(params["max_cell_rise_m"], 0.04)


if __name__ == "__main__":
    unittest.main()
