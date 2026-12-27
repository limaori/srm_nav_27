"""只使用运行参数估算普通圆形足迹的直缝宽度，不读取 CAD 或修改导航参数。"""
import math


PARAMETERS = {
    "controller_server": [
        "controller_plugins", "FollowPath.plugin", "FollowPath.safety.robot_radius",
        "FollowPath.safety.clearance_margin", "FollowPath.safety.use_center_space_costmap",
    ],
    "planner_server": [
        "planner_plugins", "GridBased.plugin", "GridBased.yastar_plugin_name",
        "GridBased.safety.robot_radius", "GridBased.safety.clearance_margin",
        "GridBased.safety.use_center_space_costmap", "GridBased.minimum_clearance",
        "GridBased.occupancy_threshold", "yastar.minimum_clearance", "yastar.occupancy_threshold",
    ],
    "local_costmap/local_costmap": [
        "robot_radius", "footprint_padding", "footprint", "resolution",
    ],
    "global_costmap/global_costmap": [
        "robot_radius", "footprint_padding", "footprint", "resolution",
    ],
}
MAX_AGE_S = 10.0
SCOPE = (
    "普通圆形足迹的直缝配置估算。ESDF 项按障碍栅格中心距离计入半格对角线修正，"
    "该修正不能直接换算成真实墙面距离。实际通过还受栅格对齐、障碍栅格化、"
    "平滑器、跟踪误差、定位误差和实车外形影响，等宽临界值不保证可通行。"
    "专用过洞区域的矩形模型与净高判定需另行检查。"
)


def estimate_gap(parameters, namespace, age_s, errors=None):
    """返回参考宽度及各约束分项。参数不全、过期或模型不支持时不输出总宽度。"""
    result = dict(status="unavailable", width_m=None, components=[], namespace=namespace,
                  age_ms=max(0, int(age_s * 1000)), scope=SCOPE, errors=list(errors or []))
    if age_s > MAX_AGE_S:
        result.update(status="stale", reason="运行参数已过期，等待重新读取")
        return result

    def number(values, key, positive=False):
        value = values.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"缺少有效运行参数 {key}")
        if value < 0 or (positive and value == 0):
            raise ValueError(f"运行参数超出范围 {key}")
        return value

    def add(label, radius, source, formula):
        result["components"].append(dict(label=label, width_m=2 * radius, source=source, formula=formula))

    def safety(values, prefix, label, grid_radius, half_diag, source):
        radius = number(values, prefix + ".safety.robot_radius", True)
        margin = number(values, prefix + ".safety.clearance_margin")
        center = values.get(prefix + ".safety.use_center_space_costmap")
        if not isinstance(center, bool):
            raise ValueError(f"缺少运行参数 {prefix}.safety.use_center_space_costmap")
        required = max(radius + margin, grid_radius) + half_diag if center else radius + margin + half_diag
        add(label, required, source,
            f"r={radius:g} m，margin={margin:g} m，半格对角线={half_diag:.5f} m，中心空间={center}")

    try:
        if result["errors"]:
            raise ValueError("运行参数未读全")
        grids = {}
        for role, label in [("local", "局部代价地图"), ("global", "全局代价地图")]:
            node = f"{role}_costmap/{role}_costmap"
            values = parameters.get(node, {})
            footprint = values.get("footprint")
            if not isinstance(footprint, str) or footprint.strip() not in ("", "[]"):
                raise ValueError(f"{label}使用多边形足迹或足迹未知，当前仅估算圆形足迹")
            radius = number(values, "robot_radius", True) + number(values, "footprint_padding")
            resolution = number(values, "resolution", True)
            grids[role] = (radius, resolution * math.sqrt(2) / 2)
            add(label, radius, node,
                f"2 × (robot_radius {values['robot_radius']:g} + footprint_padding {values['footprint_padding']:g})")

        controller = parameters.get("controller_server", {})
        if (controller.get("controller_plugins") != ["FollowPath"] or
                controller.get("FollowPath.plugin") != "srm27_minco_controller::MincoMpcController"):
            raise ValueError("当前控制器尚无对应的缝宽估算公式")
        safety(controller, "FollowPath", "控制器硬净空", *grids["local"], "controller_server")

        planner = parameters.get("planner_server", {})
        if planner.get("planner_plugins") != ["GridBased"]:
            raise ValueError("当前规划器组合尚无对应的缝宽估算公式")
        plugin = planner.get("GridBased.plugin")
        if plugin == "srm27_minco_planner::MincoPlanner":
            safety(planner, "GridBased", "MINCO 规划硬净空", *grids["global"], "planner_server")
            yastar = planner.get("GridBased.yastar_plugin_name")
            if yastar not in ("yastar", "GridBased"):
                raise ValueError("当前 YAstar 参数命名尚未支持")
        elif plugin == "srm27_nav_planner::YAstarGlobalPlanner":
            yastar = "GridBased"
        else:
            raise ValueError("当前规划器尚无对应的缝宽估算公式")
        threshold = number(planner, yastar + ".occupancy_threshold")
        if threshold != 252:
            raise ValueError("当前 YAstar 障碍阈值尚无对应的缝宽估算公式")
        clearance = number(planner, yastar + ".minimum_clearance")
        add("YAstar 搜索净空", clearance + grids["global"][1] if clearance else 0,
            "planner_server", f"2 × (minimum_clearance {clearance:g} + 半格对角线修正)")
    except (ValueError, TypeError) as exc:
        result["reason"] = str(exc)
        return result
    limiting = max(result["components"], key=lambda row: row["width_m"])
    result.update(status="ok", width_m=limiting["width_m"], bottleneck=limiting["label"],
                  reason="取各分项宽度的最大值，按运行参数估算")
    return result
