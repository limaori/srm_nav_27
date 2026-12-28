#!/usr/bin/env python3
"""Check that the surveyed UL opening agrees with Gazebo collision geometry."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'maps/rmul_slalom_tunnel/simulation'


class UlPassageSceneTest(unittest.TestCase):
    def test_bypass_blocks_both_beams_on_a_copy(self):
        from PIL import Image
        with patch.object(sys, 'path', [str(ROOT / 'src/passage/srm27_passage/scripts'), *sys.path]):
            from srm_passage import block_low_passages
        scene = ROOT / 'maps/rmul_2027/simulation'
        source = scene / 'navigation.yaml'
        config = yaml.safe_load((scene / 'sim.yaml').read_text())
        meta = yaml.safe_load(source.read_text())
        original = scene / meta['image']
        raw = original.read_bytes()
        blocked = Path(block_low_passages(source, config['passage_model']))
        self.assertNotEqual(source.parent, blocked.parent)
        self.assertEqual(original.read_bytes(), raw)
        new = yaml.safe_load(blocked.read_text())
        self.assertEqual({**meta, 'image': new['image']}, new)
        ox, oy, _ = meta['origin']
        scale = meta['resolution']
        with Image.open(original) as before, Image.open(new['image']) as after:
            for x, y, expected in [(3.8, 7.76, 0), (8.8, .84, 0)]:
                cell = (int((x - ox) / scale), before.height - 1 - int((y - oy) / scale))
                self.assertEqual(before.getpixel(cell), 254, (x, y))
                self.assertEqual(after.getpixel(cell), expected, (x, y))
            # A free target pixel alone can still be unreachable after inflation.
            from scipy.ndimage import distance_transform_edt
            import numpy as np
            params = ROOT / 'src/decision/backend/srm27_behavior/params/rmul_2027_sim.yaml'
            points = yaml.safe_load(params.read_text())['named_waypoints']
            for grid in (before, after):
                clearance = distance_transform_edt(np.asarray(grid)[::-1] >= 250) * scale
                for name, point in points.items():
                    i, j = int((point['x'] - ox) / scale), int((point['y'] - oy) / scale)
                    self.assertGreaterEqual(clearance[j, i], .45, name)

    def test_survey_matches_physical_opening(self):
        config = yaml.safe_load((SCENE / 'sim.yaml').read_text())
        lane = config['passage_model'][0]
        world = ET.parse(SCENE / 'world.sdf')

        def box(name):
            node = world.find(f".//collision[@name='{name}_collision']")
            self.assertIsNotNone(node)
            return (list(map(float, node.findtext('pose').split())),
                    list(map(float, node.findtext('geometry/box/size').split())))

        lower, lower_size = box('side-1')
        upper, upper_size = box('side1')
        lower_inner = lower[1] + lower_size[1] / 2
        upper_inner = upper[1] - upper_size[1] / 2
        self.assertAlmostEqual(upper_inner - lower_inner, 0.8)
        self.assertAlmostEqual(lane[4] * 2, upper_inner - lower_inner)
        self.assertAlmostEqual(lane[1], (upper_inner + lower_inner) / 2)
        for pose, size in ((lower, lower_size), (upper, upper_size)):
            self.assertAlmostEqual(lane[0] + lane[5], pose[0] - size[0] / 2)
            self.assertAlmostEqual(lane[0] + lane[6], pose[0] + size[0] / 2)
        roof, roof_size = box('roof')
        self.assertAlmostEqual(lane[0] + lane[7], roof[0] - roof_size[0] / 2)
        self.assertAlmostEqual(lane[0] + lane[8], roof[0] + roof_size[0] / 2)
        self.assertAlmostEqual(config['passage_surfaces'][0][1], roof[2] - roof_size[2] / 2)
        self.assertAlmostEqual(config['passage_static_half_width'], lane[4])
        self.assertLessEqual(config['passage_costmap_resolution'], 0.02)


if __name__ == '__main__':
    unittest.main()
