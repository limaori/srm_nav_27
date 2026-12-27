#!/usr/bin/env python3
"""Check that the surveyed UL opening agrees with Gazebo collision geometry."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'maps/rmul_slalom_tunnel/simulation'


class UlPassageSceneTest(unittest.TestCase):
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
