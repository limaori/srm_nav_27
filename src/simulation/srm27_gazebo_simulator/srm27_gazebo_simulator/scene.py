"""仿真入口共同使用的场景、地图与出生坐标解析。"""

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

import yaml


def load_yaml(path):
    with Path(path).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def default_config(simulator_share):
    return Path(simulator_share) / "config/srm_sim.yaml"


def legacy_world_sdf(simulator_share, world):
    share = Path(simulator_share)
    for candidate in (share / "worlds" / f"{world}.sdf",
                      share / "resource/worlds" / f"{world}_world.sdf"):
        if candidate.is_file():
            return candidate
    return None


def paired_config(map_file):
    if not map_file:
        return None
    parent = Path(map_file).parent
    path = parent / ("sim.yaml" if parent.name == "simulation" else "simulation/sim.yaml")
    return path if path.is_file() else None


def map_path(value, map_root, legacy_maps, world):
    if not value:
        return None
    path = Path(value)
    if path.is_absolute() and path.is_dir():
        candidates = (path / f"{path.name}.yaml", path / f"{world}.yaml",
                      path / "simulation" / f"{world}.yaml",
                      path / "map/simulation" / f"{world}.yaml")
        return next((candidate for candidate in candidates if candidate.is_file()), None)
    if path.is_absolute():
        return path if path.is_file() else None
    if len(path.parts) != 1:
        return None
    name = path.stem if path.suffix == ".yaml" else value
    for candidate in (Path(map_root) / name / f"{name}.yaml",
                      Path(legacy_maps) / f"{name}.yaml", Path(map_root) / f"{name}.yaml"):
        if candidate.is_file():
            return candidate
    return None


@dataclass(frozen=True)
class Scene:
    path: Path
    data: dict

    @classmethod
    def load(cls, path):
        return cls(Path(path), load_yaml(path))

    @property
    def world(self):
        return self.data["world"]

    def resource(self, key):
        value = self.data.get(key)
        if not value:
            return None
        path = self.path.parent / value
        if not path.is_file():
            raise FileNotFoundError(f"场景资源 {key} 不存在: {path}")
        return path

    @property
    def origin(self):
        pose = self.data.get("map_to_odom", {})
        xyz = tuple(float(pose.get(key, 0.0)) for key in ("x", "y", "yaw"))
        if not all(math.isfinite(value) for value in xyz):
            raise ValueError("map_to_odom 的 x、y、yaw 必须为有限数值")
        return xyz


@dataclass(frozen=True)
class Selection:
    world: str
    scene: Scene
    map_file: Path | None
    paired: bool

    @property
    def origin(self):
        return self.scene.origin if self.paired else (0.0, 0.0, 0.0)

    def prior_bundle(self, map_root):
        # 只在通行图与三维场地配对时自动选择先验。
        name = self.scene.data.get("zloc_bundle") if self.paired else None
        if name and Path(name).name != name:
            raise ValueError(f"zloc_bundle 必须是地图包名: {name}")
        return Path(map_root) / "pcd" / "map_bundles" / name if name else None


def select_scene(simulator_share, map_root, legacy_maps, *, world="", map_value="",
                 config_file="", behavior="", require_map=True):
    """显式配置优先，同图目录自动配对，最后查找旧场地和栅格。"""
    base = Scene.load(default_config(simulator_share))

    def resolve(value):
        return map_path(value, map_root, legacy_maps, world or base.world)

    selected_map = resolve(map_value)
    scene = (Scene.load(config_file)
             if config_file and Path(config_file).resolve() != base.path.resolve() else None)
    if map_value and selected_map is None and scene is None:
        raise ValueError(f"找不到仿真地图: {map_value}")
    # 显式同时指定世界和地图时，配套场景必须一致。否则 Gazebo 会启动一个世界，
    # map_server 却加载另一块场地的地图，画面看似都正常但坐标、出生点和障碍物全错。
    # 允许带 config_file 的高级用法继续显式组合自定义世界与地图。
    if world and selected_map is not None and scene is None and not config_file:
        paired_file = paired_config(selected_map)
        if paired_file:
            paired_scene = Scene.load(paired_file)
            aliases = (paired_scene.world, paired_file.parent.parent.name)
            if world not in aliases:
                raise ValueError(
                    f"世界 {world} 与地图 {selected_map} 的配套场景 "
                    f"{paired_file} 不匹配，请同时使用同名 world/map"
                )
    if scene is None:
        candidate = selected_map
        if not map_value:
            if world:
                candidate = resolve(world)
            elif behavior:
                behavior_map = resolve(behavior)
                if paired_config(behavior_map):
                    candidate = behavior_map
            if not world and candidate is None:
                candidate = resolve(base.world)
        config = paired_config(candidate)
        if config:
            proposed = Scene.load(config)
            aliases = (proposed.world, config.parent.parent.name)
            if not world or world in aliases:
                scene = proposed
                selected_map = candidate

    if scene is not None:
        aliases = (scene.world, scene.path.parent.parent.name)
        if world and world not in aliases:
            raise ValueError(f"世界 {world} 与场景 {scene.path} 中的 {scene.world} 不匹配")
        navigation_map = scene.resource("navigation_map")
        if selected_map is None and map_value and map_value not in (
                *aliases, *(f"{name}.yaml" for name in aliases)):
            raise ValueError(f"找不到仿真地图: {map_value}")
        paired_file = paired_config(selected_map)
        if navigation_map is not None and (
                selected_map is None or selected_map.resolve() == navigation_map.resolve()
                or (paired_file and paired_file.resolve() == scene.path.resolve())
                or (map_value and Path(map_value).stem in aliases
                    and len(Path(map_value).parts) == 1)):
            return Selection(scene.world, scene, navigation_map, True)
        if selected_map is not None or not require_map:
            return Selection(scene.world, scene, selected_map, False)

    # 2024/2025 旧世界与地图仍从原包路径取，指定世界时跟随它查找隧道图或普通栅格。
    chosen_world = world or base.world
    if not world and selected_map is not None:
        map_world = selected_map.stem.removesuffix("_tunnel")
        chosen_world = (map_world if legacy_world_sdf(simulator_share, map_world)
                        else base.data.get("legacy_world", base.world))
    if selected_map is None:
        selected_map = resolve(f"{chosen_world}_tunnel") or resolve(chosen_world)
    if selected_map is None and require_map:
        raise ValueError(f"找不到世界 {chosen_world} 的地图，请显式指定地图")
    return Selection(chosen_world, base, selected_map, False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulator_share")
    parser.add_argument("map_root")
    parser.add_argument("legacy_maps")
    parser.add_argument("--world", default="")
    parser.add_argument("--map", default="")
    parser.add_argument("--config", default="")
    parser.add_argument("--behavior", default="")
    parser.add_argument("--allow-no-map", action="store_true")
    args = parser.parse_args()
    try:
        selection = select_scene(
            args.simulator_share, args.map_root, args.legacy_maps, world=args.world,
            map_value=args.map, config_file=args.config, behavior=args.behavior,
            require_map=not args.allow_no_map)
        scene = selection.scene
        robot = scene.data["robot"]
        fields = {
            "world": selection.world,
            "config_world": scene.world,
            "config": scene.path,
            "world_sdf": scene.resource("world_sdf") or "",
            "map": selection.map_file or "",
            "prior_bundle": selection.prior_bundle(args.map_root) or "",
            "paired": "True" if selection.paired else "False",
            "trajectory_source": scene.data.get("trajectory_source", "") if selection.paired else "",
            "map_to_odom": " ".join(map(str, selection.origin)),
            **{f"spawn_{axis}": robot[axis] for axis in ("x", "y", "yaw")},
        }
        sys.stdout.write("".join(f"{key}={value}\n" for key, value in fields.items()))
    except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
        parser.exit(2, f"[错误] {error}\n")


if __name__ == "__main__":
    main()
