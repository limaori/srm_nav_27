# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

"""为实车和仿真装配同一通道几何、独立 srm27_passage 插件与自转门控链。"""

import math
from pathlib import Path

import yaml
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from srm27_robot_description import load_geometry


def _finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:
        return False


def passage_geometry(profile, geometry, *, real=False):
    """常态洞哨只在过洞时使用同一车模文件里的折叠截面。"""
    dongshao = geometry.get("dongshao", {})
    if profile.get("passage_model") and dongshao.get("mode") == "normal":
        return load_geometry(dongshao["geometry_file"], dongshao_mode="passage", real=real)
    return geometry


def _semantic_map_path(map_file, semantic_file=None):
    """Resolve the map sidecar, including maps stored under a simulation/ folder."""
    if semantic_file:
        path = Path(semantic_file)
        if not path.is_file():
            raise ValueError(f"语义地图不存在: {path}")
        return path
    map_path = Path(map_file).resolve()
    candidates = [map_path.parent / "semantic_map.yaml"]
    if map_path.parent.name == "simulation":
        candidates.append(map_path.parent.parent / "semantic_map.yaml")
    for path in candidates:
        if path.exists() or path.is_symlink():
            return path
    return None


def _semantic_forbidden_polygons(path, width, height, resolution, origin):
    """Validate the sidecar as a whole, then return only forbidden polygons in cells."""
    if path is None:
        return []
    if path.is_symlink():
        raise ValueError(f"语义地图是符号链接，拒绝读取: {path}")
    try:
        root = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"语义地图无法读取: {path}") from exc
    if not isinstance(root, dict) or root.get("frame_id", "map") != "map":
        raise ValueError("语义地图必须是 map 坐标系对象")
    zones = root.get("zones")
    if not isinstance(zones, list) or len(zones) > 128:
        raise ValueError("语义地图 zones 必须是最多 128 个区域的列表")
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    codes = set()
    forbidden = []
    for index, zone in enumerate(zones, 1):
        if not isinstance(zone, dict):
            raise ValueError(f"第 {index} 个语义区格式无效")
        code, zone_type = zone.get("code"), zone.get("type", "")
        if not isinstance(code, str) or not code or len(code) > 64 or code in codes:
            raise ValueError(f"第 {index} 个语义区 code 无效或重复")
        if not isinstance(zone_type, str) or len(zone_type) > 64:
            raise ValueError(f"第 {index} 个语义区 type 无效")
        codes.add(code)
        spin = zone.get("max_spin", 5.0)
        if not _finite_number(spin) or not 0.0 <= spin <= 20.0:
            raise ValueError(f"第 {index} 个语义区 max_spin 无效")
        polygon = zone.get("polygon")
        if not isinstance(polygon, list) or not 3 <= len(polygon) <= 256:
            raise ValueError(f"第 {index} 个语义区需要 3–256 个多边形顶点")
        points = []
        for point in polygon:
            if not isinstance(point, (list, tuple)) or len(point) < 2:
                raise ValueError(f"第 {index} 个语义区顶点格式无效")
            x, y = point[0], point[1]
            if not _finite_number(x) or not _finite_number(y):
                raise ValueError(f"第 {index} 个语义区坐标无效")
            dx, dy = x - ox, y - oy
            u = (c * dx + s * dy) / resolution
            v = (-s * dx + c * dy) / resolution
            if not (-1e-6 <= u <= width + 1e-6 and -1e-6 <= v <= height + 1e-6):
                raise ValueError(f"第 {index} 个语义区顶点位于地图外")
            # Keep polygon boundaries on the raster instead of mapping the
            # upper/right map edge to the first pixel outside the image.
            u = min(width - 1.0, max(0.0, u))
            v = min(height - 1.0, max(0.0, v))
            points.append((u, height - 1.0 - v))
        area = sum(points[i][0] * points[(i + 1) % len(points)][1] -
                   points[(i + 1) % len(points)][0] * points[i][1]
                   for i in range(len(points)))
        if abs(area) < 1e-6:
            raise ValueError(f"第 {index} 个语义区面积为零")
        if zone_type.strip().lower() == "forbidden" or code.lower() == "enemy_supply_zone":
            forbidden.append(points)
    return forbidden


def navigation_map_copy(map_file, passages=(), semantic_file=None):
    """Create a temporary occupied-grid copy for blocked passages and semantic no-go zones."""
    import atexit
    import shutil
    import tempfile
    from PIL import Image, ImageDraw

    map_path = Path(map_file).resolve()
    data = yaml.safe_load(map_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("导航地图 YAML 必须是对象")
    if not isinstance(data.get("origin"), (list, tuple)) or len(data["origin"]) != 3:
        raise ValueError("导航地图 origin 无效")
    ox, oy, yaw = data["origin"]
    scale = data["resolution"]
    if not all(_finite_number(value) for value in (ox, oy, yaw, scale)) or scale <= 0.0:
        raise ValueError("导航地图 origin 或 resolution 无效")
    c, s = math.cos(yaw), math.sin(yaw)
    if not isinstance(data.get("image"), str) or not data["image"].strip():
        raise ValueError("导航地图 image 路径无效")
    image_path = Path(data["image"])
    if not image_path.is_absolute():
        image_path = map_path.parent / image_path
    with Image.open(image_path) as source:
        image = source.convert("L")
    draw = ImageDraw.Draw(image)
    for ax, ay, bx, by, half_width, _, _, start, end in passages or ():
        length = math.hypot(bx - ax, by - ay)
        if not math.isfinite(length) or length <= 0.0:
            raise ValueError("封洞配置中心线无效")
        dx, dy = (bx - ax) / length, (by - ay) / length
        corners = []
        for along, side in ((start, -1), (end, -1), (end, 1), (start, 1)):
            x = ax + along * dx - side * half_width * dy - ox
            y = ay + along * dy + side * half_width * dx - oy
            corners.append(((c*x + s*y) / scale, image.height - 1 - (c*y - s*x) / scale))
        draw.polygon(corners, fill=255 if int(data.get("negate", 0)) else 0)
    semantic_path = _semantic_map_path(map_path, semantic_file)
    polygons = _semantic_forbidden_polygons(
        semantic_path, image.width, image.height, scale, (ox, oy, yaw))
    for polygon in polygons:
        draw.polygon(polygon, fill=255 if int(data.get("negate", 0)) else 0)
    if not passages and not polygons:
        return str(map_path)
    directory = Path(tempfile.mkdtemp(prefix="srm27_navigation_map_"))
    atexit.register(shutil.rmtree, directory, ignore_errors=True)
    data["image"] = str(directory / "navigation.pgm")
    image.save(data["image"])
    target = directory / "navigation.yaml"
    target.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return str(target)


def block_low_passages(map_file, passages, semantic_file=None):
    """Block inapplicable low passages and semantic no-go zones on a temporary map copy."""
    return navigation_map_copy(map_file, passages, semantic_file)


def apply_semantic_forbidden_zones(map_file, semantic_file=None):
    """Apply semantic no-go zones without requiring a passage profile."""
    return navigation_map_copy(map_file, (), semantic_file)


def calibrated_profile(profile_file, map_file, model):
    """启动脚本预检和 launch 共用校验，避免硬件启动后才发现地图或车型不符。"""
    profile = yaml.safe_load(Path(profile_file).read_text(encoding="utf-8"))
    if not isinstance(profile, dict) or profile.get("calibrated") is not True:
        raise ValueError("实车通道配置必须显式标记 calibrated: true，禁止未标定启用过洞")
    expected_map = profile.get("map_name")
    if expected_map and Path(map_file).stem != str(expected_map):
        raise ValueError(f"实车通道配置绑定地图 {expected_map}，与当前加载地图 {Path(map_file).stem} 不一致")
    if model == "dongshao" and not expected_map:
        raise ValueError("洞哨通道配置必须用 map_name 绑定实车地图")
    if profile.get("robot_model", model) != model:
        raise ValueError(f"通道配置绑定车型 {profile['robot_model']}，与当前车型 {model} 不一致")
    if not profile.get("passage_model"):
        raise ValueError("通道配置缺少门洞记录")
    return profile


def configure_real_passages(config, profile_file, map_file, model, mode, geometry_file=None):
    profile = calibrated_profile(profile_file, map_file, model)
    active = load_geometry(geometry_file, model=model, real=True, dongshao_mode=mode)
    if model == "dongshao" and "dongshao" not in active:
        raise ValueError("洞哨过洞必须使用洞哨车体几何")
    folded = passage_geometry(profile, active, real=True)
    collision = folded["collision"]
    height = collision.get("terrain_vehicle_height", collision["overall_height"])
    calibrated_height = profile.get("terrain_vehicle_height", 0.0)
    if (not profile.get("passage_model") or isinstance(calibrated_height, bool)
            or not isinstance(calibrated_height, (int, float))
            or not height <= calibrated_height < 2.0):
        raise ValueError("实车通道配置缺少门洞记录或车体超过场地校验高度")
    configure_passages(config, profile["passage_model"], folded, profile.get("passage_surfaces", []),
                       float(profile.get("passage_static_half_width", 0.0)),
                       resolution=profile.get("passage_costmap_resolution"),
                       active_geometry=active, real=True)


def configure_passages(config, passages, geometry, surfaces, static_half_width=0.0, *,
                       resolution=None, active_geometry=None, real=False):
    if not passages:
        return
    if not math.isfinite(static_half_width) or static_half_width < 0.0:
        raise ValueError("通道静态半宽必须为非负有限数值")
    if resolution is not None:
        resolution = float(resolution)
        if not math.isfinite(resolution) or not 0.01 <= resolution <= 0.05:
            raise ValueError("通道代价地图分辨率必须在 0.01–0.05 m")
    model = []
    for row in passages:
        if len(row) != 9 or not all(
            isinstance(value, (float, int)) and math.isfinite(value) for value in row
        ):
            raise ValueError("过洞配置每行需要九个有限数值")
        ax, ay, bx, by, width, wall_begin, wall_end, portal_begin, portal_end = row
        length = math.hypot(bx - ax, by - ay)
        if not (
            length >= 0.1 and width > 0.0
            and wall_begin <= portal_begin < portal_end <= wall_end
            and 0.0 <= portal_begin < portal_end <= length
        ):
            raise ValueError("过洞中心线、侧壁范围或门洞截面无效")
        model.extend(map(float, row))

    collision = geometry["collision"]
    height = collision.get("terrain_vehicle_height", collision["overall_height"])
    if not 0.0 < collision["overall_height"] <= height < 2.0:
        raise ValueError("过洞净高必须覆盖车体物理高度")
    if len(surfaces) != len(passages):
        raise ValueError("通道与地面标定数量不一致")
    surface_model = []
    for row in surfaces:
        if (len(row) < 2 or len(row) % 2 or not all(
                isinstance(value, (float, int)) and math.isfinite(value) for value in row)
                or abs(row[0]) > 0.5 or not height < row[1] <= 2.0):
            raise ValueError("每条通道需要标定横坡、梁下净高和可选纵向地面点")
        knots = row[2::2]
        if any(left >= right for left, right in zip(knots, knots[1:])):
            raise ValueError("通道纵向地面点必须沿通道轴严格递增")
        surface_model.extend(map(float, [*row[:2], len(knots), *row[2:]]))
    length, width = collision.get("passage_size_xy", geometry["chassis"]["size_xy"])
    half_size = [float(length) / 2, float(width) / 2]
    if not all(math.isfinite(value) and 0.0 < value < 1.0 for value in half_size):
        raise ValueError("过洞需要有效的车体长宽")
    corner_cut = 0.0 if "dongshao" in geometry else float(geometry["chassis"].get("corner_cut_m", 0.0))
    if not math.isfinite(corner_cut) or not 0.0 <= corner_cut < min(half_size):
        raise ValueError("过洞需要有效的车体切角尺寸")
    # 规划预留 ±0.05 rad 的对齐误差，控制再按实时航向验证制动扫掠体。
    size = [
        half_size[0] * math.cos(0.05) + half_size[1] * math.sin(0.05) + 0.005,
        half_size[1] * math.cos(0.05) + half_size[0] * math.sin(0.05) + 0.005,
    ]
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    if follow["plugin"] != "srm27_minco_controller::MincoMpcController":
        raise ValueError("过洞需要 MINCO FollowPath 作为执行器")
    lowering = active_geometry is not None and active_geometry is not geometry
    follow["passage"] = {
        "model": model,
        "half_size": half_size,
        "lateral_offset": float(collision.get("passage_lateral_offset", 0.0)),
        "forward_yaw": float(collision.get("passage_forward_yaw", 0.0)),
        "corner_cut": corner_cut,
        "turn_radius": float(collision.get("passage_turn_radius", 0.0)),
        "static_half_width": static_half_width,
        "lower_gimbal": lowering or "dongshao" not in geometry,
    }
    config["controller_server"]["ros__parameters"]["general_goal_checker"].setdefault(
        "passage_xy_tolerance", 0.14,
    )
    progress = config["controller_server"]["ros__parameters"].get("progress_checker", {})
    if progress.get("plugin") == "nav2_controller::SimpleProgressChecker":
        progress["plugin"] = "srm27_passage::PassageProgressChecker"
    # Passage alignment may intentionally hold the chassis stationary while the
    # protocol yaw request is being settled. Give the custom checker enough
    # time to receive the passage state before the generic no-motion watchdog
    # can abort a valid lock attempt.
    progress["movement_time_allowance"] = max(
        float(progress.get("movement_time_allowance", 10.0)), 30.0)

    bt_params = config.get("bt_navigator", {}).get("ros__parameters", {})
    plugin_libs = bt_params.get("plugin_lib_names")
    if isinstance(plugin_libs, list) and "srm27_passage_bt_nodes" not in plugin_libs:
        plugin_libs.append("srm27_passage_bt_nodes")

    planner = config["planner_server"]["ros__parameters"]["GridBased"]
    safety = follow["safety"]
    # 通道装配沿用配置的导航半径，不按 CAD 外接圆抬高。
    safety["use_center_space_costmap"] = True
    # 洞哨 passage 姿态的横向包络是按压低后的 CAD 截面计算的。
    # fakeyaw 公共参数里的 0.388 m + 0.06 m 余量适用于开阔场地，
    # 放进半宽约 0.35 m 的门洞会让 MINCO 先验净空阈值大于洞内真实余量，
    # 规划器因此在门洞中反复报 validation_failed。这里仅对 passage 姿态
    # 使用压低截面的硬包络，控制器仍用 passage.half_size 做扫掠碰撞检查。
    dongshao_passage = (
        "dongshao" in geometry and geometry.get("dongshao", {}).get("mode") == "passage"
    )
    if dongshao_passage:
        # 实车保留实测半径和制动配置，不能把仿真专用的圆形净空缩减扩散到全场。
        if not real:
            passage_half_width = min(half_size)
            safety["robot_radius"] = min(
                float(safety.get("robot_radius", passage_half_width)), passage_half_width - 0.1015)
            safety["clearance_margin"] = 0.0
        # The generic open-space optimizer margin (0.15 m in fakeyaw) makes
        # the passage objective infeasible even when the hard swept footprint
        # has valid clearance. Keep a small numerical cushion here. The hard
        # validator and passage executor still enforce the actual footprint.
        minco = follow.setdefault("minco", {})
        minco["optimization_clearance_margin"] = min(
            float(minco.get("optimization_clearance_margin", 0.02)), 0.02)
        # Slow only the passage trajectory so the optimizer does not cut the
        # entrance corner at the global 3 m/s cap. The cap is applied to the
        # planner copy in MincoPlannerParams. Keep FollowPath free of limits
        # here because speed_limits.yaml is the single source for controller
        # limits and duplicate values are rejected during launch.
    circle = round(safety["robot_radius"] + safety.get("clearance_margin", 0.0) + 0.01, 6)
    config["planner_server"]["ros__parameters"]["passage_model"] = list(model)
    if planner.get("plugin") == "srm27_minco_planner::MincoPlanner":
        planner.setdefault("safety", {})["use_center_space_costmap"] = True
    obstacle_intensity = 0.03
    for name in ("local_costmap", "global_costmap"):
        costmap = config[name][name]["ros__parameters"]
        if resolution is not None:
            costmap["resolution"] = resolution
        if name == "local_costmap" and "update_rate" in geometry.get("lidar", {}):
            costmap["update_frequency"] = max(
                costmap["update_frequency"], float(geometry["lidar"]["update_rate"]))
        # Keep the broad costmap footprint for ordinary obstacle avoidance.  The
        # passage-specific reduction above is consumed by MINCO validation and
        # the passage executor's rectangular sweep, while shrinking the costmap
        # footprint would make the static map lose its normal obstacle margin.
        costmap["robot_radius"] = max(circle, costmap["robot_radius"])
        if "intensity_voxel_layer" in costmap:
            voxel = costmap["intensity_voxel_layer"]
            voxel["footprint_clearing_enabled"] = False
            voxel["retain_point_bounds"] = True
            obstacle_intensity = max(obstacle_intensity, voxel.get("min_obstacle_intensity", 0.1))
        if "inflation_layer" in costmap:
            inflation = costmap["inflation_layer"]
            inflation["inflation_radius"] = max(circle, inflation["inflation_radius"])
        if "passage_layer" not in costmap["plugins"]:
            costmap["plugins"].append("passage_layer")
        costmap["passage_layer"] = {
            "plugin": "srm27_passage::PassageLayer",
            # ROS 2 的参数解析器不接受 YAML 别名，每个节点持有独立列表。
            "half_size": list(size),
            "corner_cut": corner_cut,
            "model": list(model),
            "static_half_width": static_half_width,
            "route_exclusion": name == "global_costmap",
        }
    for name in ("terrain_analysis", "terrain_analysis_ext"):
        terrain = config[name]["ros__parameters"]
        terrain["vehicleHeight"] = height
        if lowering:
            active = active_geometry["collision"]
            terrain["vehicleHeight"] = active.get("terrain_vehicle_height", active["overall_height"])
            terrain["passage_vehicle_height"] = height
        terrain["passage_model"] = list(model)
        terrain["passage_surfaces"] = list(surface_model)
        terrain["passage_obstacle_intensity"] = obstacle_intensity


def configure_passage_goal_recovery(config):
    planner = config["planner_server"]["ros__parameters"]["GridBased"]
    if planner.get("plugin") != "srm27_nav_planner::YAstarGlobalPlanner":
        return
    controller = config["controller_server"]["ros__parameters"]
    checker = controller.get("general_goal_checker", {})
    tolerance = float(checker.get("xy_goal_tolerance", 0.0))
    # 重规划终点保持在原请求容差内，且给停车误差保留至少一半余量。
    planner.setdefault(
        "goal_recovery_radius",
        min(0.15, 0.5 * tolerance, float(planner.get("goal_snap_max_radius", 0.4))),
    )


def passage_spin_guard_node(namespace, use_sim_time, upstream, require_map, condition):
    return Node(
        package="srm27_passage",
        executable="passage_spin_guard.py",
        namespace=namespace,
        condition=condition,
        parameters=[{
            "use_sim_time": use_sim_time,
            "upstream_topic": upstream,
            "require_map_to_odom": ParameterValue(require_map, value_type=bool),
        }],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        output="screen",
    )
