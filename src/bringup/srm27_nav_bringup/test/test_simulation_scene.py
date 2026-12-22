#!/usr/bin/env python3
"""核对安装后的场景资源、旧地图兼容和自定义场地发现。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from ament_index_python.packages import get_package_share_directory
from srm27_gazebo_simulator.scene import legacy_world_sdf, select_scene


SIM = Path(get_package_share_directory("srm27_gazebo_simulator"))
LEGACY = Path(get_package_share_directory("srm27_nav_bringup")) / "map/simulation"


class SimulationSceneTest(unittest.TestCase):
    def select(self, **overrides):
        return select_scene(SIM, SIM / "maps", LEGACY, **overrides)

    def test_default_config_links_world_grid_and_tf(self):
        selection = self.select()
        self.assertEqual(selection.world, "rmuc_2027")
        self.assertTrue(selection.paired)
        self.assertEqual(selection.map_file.name, "navigation.yaml")
        self.assertEqual(selection.origin, (3.825, 8.025, 0.0))
        self.assertEqual(selection.scene.resource("world_sdf").name, "world.sdf")

    def test_slalom_uses_finer_navigation_map_without_changing_tunnel(self):
        normal = self.select(map_value="rmul_slalom")
        self.assertTrue(normal.paired)
        self.assertEqual(normal.map_file.name, "navigation_8mm.yaml")
        self.assertTrue(normal.map_file.is_file())
        tunnel = self.select(map_value="rmul_slalom_tunnel")
        self.assertTrue(tunnel.paired)
        self.assertEqual(tunnel.map_file.name, "rmul_slalom_tunnel.yaml")

    def test_legacy_world_and_explicit_lab_map(self):
        for name in ("rmuc_2025", "rmuc_2024", "rmul_2024"):
            with self.subTest(name=name):
                selection = self.select(map_value=name)
                self.assertEqual(selection.world, name)
                self.assertTrue(legacy_world_sdf(SIM, name).is_file())
                self.assertEqual(selection.map_file.name, f"{name}.yaml")
                self.assertFalse(selection.paired)
        selection = self.select(world="rmuc_2025")
        self.assertEqual(selection.map_file.name, "rmuc_2025_tunnel.yaml")

        selection = self.select(map_value="219_1121")
        self.assertEqual(selection.world, "srm_empty")
        self.assertTrue(selection.paired)
        self.assertEqual(selection.map_file.name, "219_1121.yaml")
        self.assertEqual(selection.origin, (0.985, 0.885, 0.0))

    def test_unregistered_scene_and_explicit_map(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            arena = root / "test_arena"
            scene_dir = arena / "simulation"
            scene_dir.mkdir(parents=True)
            (arena / "test_arena.yaml").touch()
            (scene_dir / "navigation.yaml").touch()
            (scene_dir / "sim.yaml").write_text(
                "world: test_arena\nnavigation_map: navigation.yaml\n"
                "map_to_odom: {x: 1.0, y: 2.0, yaw: 0.5}\n")
            paired = select_scene(SIM, root, LEGACY, map_value=str(arena))
            self.assertEqual(paired.world, "test_arena")
            self.assertEqual(paired.map_file, scene_dir / "navigation.yaml")
            self.assertEqual(paired.origin, (1.0, 2.0, 0.5))

            other = root / "test_arena.yaml"
            other.touch()
            selected = select_scene(
                SIM, root, LEGACY, config_file=str(scene_dir / "sim.yaml"),
                map_value=str(other))
            self.assertEqual(selected.map_file, other)
            self.assertFalse(selected.paired)


if __name__ == "__main__":
    unittest.main()
