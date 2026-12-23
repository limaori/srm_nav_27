#!/usr/bin/env python3
"""核对安装后的场景资源、旧地图兼容和自定义场地发现。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import math
import xml.etree.ElementTree as ET
import unittest

from ament_index_python.packages import get_package_share_directory
from srm27_gazebo_simulator.scene import legacy_world_sdf, select_scene
import yaml


SIM = Path(get_package_share_directory("srm27_gazebo_simulator"))
LEGACY = Path(get_package_share_directory("srm27_nav_bringup")) / "map/simulation"
ROOT = Path(__file__).resolve().parents[4]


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

        # Custom lab maps are user data and can be renamed or removed locally.
        with TemporaryDirectory() as directory:
            root = Path(directory)
            lab = root / "219_1121"
            (lab / "simulation").mkdir(parents=True)
            (lab / "219_1121.yaml").touch()
            (lab / "simulation/sim.yaml").write_text(yaml.safe_dump({
                "world": "srm_empty", "navigation_map": "../219_1121.yaml",
                "map_to_odom": {"x": 0.985, "y": 0.885, "yaw": 0.0},
            }))
            selection = select_scene(SIM, root, LEGACY, map_value="219_1121")
            self.assertEqual(selection.world, "srm_empty")
            self.assertTrue(selection.paired)
            self.assertEqual(selection.map_file.name, "219_1121.yaml")
            self.assertEqual(selection.origin, (0.985, 0.885, 0.0))

    def test_explicit_world_and_map_must_use_the_same_paired_scene(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            scene_dir = root / "ULWZXT2" / "simulation"
            scene_dir.mkdir(parents=True)
            (root / "ULWZXT2" / "ULWZXT2.yaml").touch()
            (scene_dir / "sim.yaml").write_text(
                "world: ULWZXT2\nnavigation_map: ../ULWZXT2.yaml\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "不匹配"):
                select_scene(
                    SIM,
                    root,
                    LEGACY,
                    world="rmul_2027",
                    map_value=str(root / "ULWZXT2" / "ULWZXT2.yaml"),
                )

    def test_ulwzxt2_spawn_is_free_and_clear_of_world_colliders(self):
        scene_dir = ROOT / "maps/ULWZXT2/simulation"
        config = yaml.safe_load((scene_dir / "sim.yaml").read_text(encoding="utf-8"))
        map_path = ROOT / "maps/ULWZXT2/ULWZXT2.yaml"
        map_info = yaml.safe_load(map_path.read_text(encoding="utf-8"))
        image_path = map_path.parent / map_info["image"]

        # PGM is P5 with a short GIMP comment in its header.
        data = image_path.read_bytes()
        offset = 0
        tokens = []
        while len(tokens) < 4:
            while data[offset] in b" \t\r\n":
                offset += 1
            if data[offset] == ord("#"):
                while data[offset] not in b"\r\n":
                    offset += 1
                continue
            start = offset
            while data[offset] not in b" \t\r\n":
                offset += 1
            tokens.append(data[start:offset].decode("ascii"))
        if data[offset:offset + 2] == b"\r\n":
            offset += 2
        else:
            offset += 1
        width, height = int(tokens[1]), int(tokens[2])
        x, y = config["robot"]["x"], config["robot"]["y"]
        col = int((x - map_info["origin"][0]) / map_info["resolution"])
        row = height - 1 - int((y - map_info["origin"][1]) / map_info["resolution"])
        self.assertGreaterEqual(col, 0)
        self.assertLess(col, width)
        self.assertGreaterEqual(row, 0)
        self.assertLess(row, height)
        self.assertGreaterEqual(data[offset + row * width + col], 220)
        self.assertAlmostEqual(x, 0.116657, places=6)
        self.assertAlmostEqual(y, -0.066949, places=6)
        self.assertAlmostEqual(config["map_to_odom"]["x"], x, places=6)
        self.assertAlmostEqual(config["map_to_odom"]["y"], y, places=6)
        self.assertLessEqual(config["robot"]["z"], 0.005)

        import numpy as np
        from scipy.ndimage import distance_transform_edt, map_coordinates
        from srm27_robot_description import load_geometry

        # Use the same conservative signed-distance interpolation as ESDF2D,
        # including the half-cell diagonal subtracted from occupied cell centers.
        cells = np.frombuffer(data, dtype=np.uint8, offset=offset).reshape(height, width)[::-1]
        occupied = (255 - cells.astype(float)) / 255 > map_info["occupied_thresh"]
        distance = (distance_transform_edt(~occupied) - distance_transform_edt(occupied))
        distance *= map_info["resolution"]
        distance = np.sign(distance) * np.maximum(
            0, np.abs(distance) - map_info["resolution"] / math.sqrt(2))
        grid_x = (x - map_info["origin"][0]) / map_info["resolution"] - 0.5
        grid_y = (y - map_info["origin"][1]) / map_info["resolution"] - 0.5
        clearance = float(map_coordinates(distance, [[grid_y], [grid_x]], order=1)[0])
        radius = load_geometry(model="dongshao")["collision"]["mesh_swept_radius"]
        self.assertEqual(config["navigation_use_mesh_envelope"], "auto")
        self.assertGreater(clearance, radius + 0.06 + 0.01)

        world = ET.parse(scene_dir / "world.sdf").getroot()
        for collision in world.findall(".//model/link/collision"):
            geometry = collision.find("geometry")
            pose = collision.findtext("pose", "0 0 0 0 0 0")
            cx, cy, _, _, _, yaw = map(float, pose.split())
            box = geometry.find("box")
            cylinder = geometry.find("cylinder")
            if box is not None:
                length, thickness, _ = map(float, box.findtext("size").split())
                dx, dy = x - cx, y - cy
                u = dx * math.cos(yaw) + dy * math.sin(yaw)
                v = -dx * math.sin(yaw) + dy * math.cos(yaw)
                gap = math.hypot(max(abs(u) - length / 2, 0),
                                 max(abs(v) - thickness / 2, 0))
            elif cylinder is not None:
                gap = (math.hypot(x - cx, y - cy)
                       - float(cylinder.findtext("radius")))
            else:
                continue
            self.assertGreater(gap, radius + 0.06 + 0.01, collision.get("name"))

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
