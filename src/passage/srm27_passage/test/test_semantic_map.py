#!/usr/bin/env python3
# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

"""Static-map integration tests for the semantic no-go sidecar."""

import math
from pathlib import Path
import sys

from PIL import Image
import pytest
import yaml

SCRIPT_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))
from srm_passage import apply_semantic_forbidden_zones  # noqa: E402


def _world(origin, resolution, u, v):
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    return [ox + resolution * (c * u - s * v),
            oy + resolution * (s * u + c * v)]


@pytest.mark.parametrize(("negate", "occupied"), [(0, 0), (1, 255)])
def test_semantic_forbidden_zone_is_rasterized_with_rotated_origin(tmp_path, negate, occupied):
    arena = tmp_path / "arena"
    simulation = arena / "simulation"
    simulation.mkdir(parents=True)
    origin, resolution = [2.0, -1.0, math.pi / 2], 0.5
    source_image = arena / "navigation.pgm"
    Image.new("L", (20, 12), 254).save(source_image)
    map_file = simulation / "navigation.yaml"
    map_data = {"image": "../navigation.pgm", "resolution": resolution,
                "origin": origin, "negate": negate}
    map_file.write_text(yaml.safe_dump(map_data), encoding="utf-8")
    semantic_file = arena / "semantic_map.yaml"
    polygon = [_world(origin, resolution, u, v)
               for u, v in ((3, 3), (9, 3), (9, 8), (3, 8))]
    semantic_file.write_text(yaml.safe_dump({"frame_id": "map", "zones": [{
        "code": "enemy_supply_zone", "type": "forbidden", "max_spin": 0,
        "polygon": polygon,
    }]}), encoding="utf-8")

    blocked_yaml = Path(apply_semantic_forbidden_zones(map_file))
    assert blocked_yaml != map_file
    assert yaml.safe_load(blocked_yaml.read_text(encoding="utf-8"))["image"] != "../navigation.pgm"
    with Image.open(yaml.safe_load(blocked_yaml.read_text(encoding="utf-8"))["image"]) as blocked:
        assert blocked.getpixel((6, 6)) == occupied
        assert blocked.getpixel((15, 9)) == 254
    with Image.open(source_image) as original:
        assert original.getpixel((6, 6)) == 254


def test_semantic_empty_map_keeps_original_and_invalid_map_fails_closed(tmp_path):
    arena = tmp_path / "arena"
    arena.mkdir()
    map_file = arena / "arena.yaml"
    Image.new("L", (10, 8), 254).save(arena / "arena.pgm")
    map_file.write_text(yaml.safe_dump({"image": "arena.pgm", "resolution": 0.1,
                                        "origin": [0, 0, 0], "negate": 0}), encoding="utf-8")
    semantic_file = arena / "semantic_map.yaml"
    semantic_file.write_text("frame_id: map\nzones: []\n", encoding="utf-8")
    assert apply_semantic_forbidden_zones(map_file) == str(map_file.resolve())

    semantic_file.write_text(yaml.safe_dump({"frame_id": "odom", "zones": []}), encoding="utf-8")
    with pytest.raises(ValueError, match="map 坐标系"):
        apply_semantic_forbidden_zones(map_file)


def test_enemy_code_is_blocked_even_with_legacy_zone_type(tmp_path):
    arena = tmp_path / "arena"
    arena.mkdir()
    map_file = arena / "arena.yaml"
    Image.new("L", (10, 8), 254).save(arena / "arena.pgm")
    map_file.write_text(yaml.safe_dump({"image": "arena.pgm", "resolution": 0.1,
                                        "origin": [0, 0, 0], "negate": 0}), encoding="utf-8")
    polygon = [[0.1, 0.1], [0.7, 0.1], [0.7, 0.6], [0.1, 0.6]]
    (arena / "semantic_map.yaml").write_text(yaml.safe_dump({"frame_id": "map", "zones": [{
        "code": "enemy_supply_zone", "type": "supply", "polygon": polygon,
    }]}), encoding="utf-8")
    blocked_yaml = Path(apply_semantic_forbidden_zones(map_file))
    data = yaml.safe_load(blocked_yaml.read_text(encoding="utf-8"))
    with Image.open(data["image"]) as blocked:
        assert blocked.getpixel((3, 3)) == 0


def test_invalid_numeric_values_fail_closed(tmp_path):
    arena = tmp_path / "arena"
    arena.mkdir()
    map_file = arena / "arena.yaml"
    Image.new("L", (10, 8), 254).save(arena / "arena.pgm")
    map_file.write_text(yaml.safe_dump({"image": "arena.pgm", "resolution": 0.1,
                                        "origin": [0, 0, 0], "negate": 0}), encoding="utf-8")
    huge = 10 ** 500
    (arena / "semantic_map.yaml").write_text(yaml.safe_dump({"frame_id": "map", "zones": [{
        "code": "enemy_supply_zone", "type": "forbidden", "max_spin": 0,
        "polygon": [[huge, 0], [1, 0], [1, 1]],
    }]}), encoding="utf-8")
    with pytest.raises(ValueError, match="坐标无效"):
        apply_semantic_forbidden_zones(map_file)


def test_semantic_sidecar_symlink_fails_closed(tmp_path):
    arena = tmp_path / "arena"
    arena.mkdir()
    map_file = arena / "arena.yaml"
    Image.new("L", (10, 8), 254).save(arena / "arena.pgm")
    map_file.write_text(yaml.safe_dump({"image": "arena.pgm", "resolution": 0.1,
                                        "origin": [0, 0, 0], "negate": 0}), encoding="utf-8")
    target = tmp_path / "semantic_map.yaml"
    target.write_text("frame_id: map\nzones: []\n", encoding="utf-8")
    (arena / "semantic_map.yaml").symlink_to(target)
    with pytest.raises(ValueError, match="符号链接"):
        apply_semantic_forbidden_zones(map_file)


@pytest.mark.parametrize("grid", ["rmul_2027.yaml", "simulation/navigation.yaml"])
def test_paired_ul_map_protects_opposing_supply_only(grid):
    arena = SCRIPT_DIR.parents[3] / "maps/rmul_2027"
    source = arena / grid
    original = yaml.safe_load(source.read_text(encoding="utf-8"))
    zones = yaml.safe_load((arena / "semantic_map.yaml").read_text(encoding="utf-8"))["zones"]
    by_code = {z["code"]: z for z in zones}
    assert by_code["central_control_zone"]["max_spin"] == 8
    assert by_code["friendly_supply_zone"]["max_spin"] == 5
    assert by_code["enemy_supply_zone"]["type"] == "forbidden"
    output = Path(apply_semantic_forbidden_zones(source))
    assert output != source
    meta = yaml.safe_load(output.read_text(encoding="utf-8"))
    with Image.open(meta["image"]) as mask, Image.open(source.parent / original["image"]) as base:
        def cell(x, y):
            ox, oy, _ = meta["origin"]
            return int((x - ox) / meta["resolution"]), mask.height - 1 - int((y - oy) / meta["resolution"])
        for x, y in ((1.425, 7.225), (6.30, 4.30)):
            assert mask.getpixel(cell(x, y)) == base.getpixel(cell(x, y)) > 200
        assert base.getpixel(cell(11.175, 1.375)) > 200
        for x, y in ((11.175, 1.375), (9.83, 2.27), (12.27, 0.33)):
            assert mask.getpixel(cell(x, y)) == 0
