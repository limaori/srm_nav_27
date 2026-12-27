#!/usr/bin/env python3
# Copyright 2026 SRM
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""云台系 TF 树的**方向**回归（2026-11-08，方案 §4.1 的补漏）。

为什么必须管方向：代价地图 / 行为树 / 假车头查的是 TF（`odom -> gimbal_yaw_fake`）。
只要 `odom -> gimbal_yaw` 这一段还经过 `base_link`（即还经过关节角），云台快转时那
±56° 的误差就**照样进代价地图** —— 只把 `/odometry` 改成云台位姿是不够的。

所以链路要满足三件事，这里逐条钉住：
1. URDF 能把根反过来：`gimbal_is_root:=true` 时 `gimbal_yaw` 是根、`base_link` 挂在它下面
   （关节 origin 的 z 变成 -chassis_top），默认 false 时保持原方向；
2. 两种方向下"底盘原点相对雷达"的安装位姿必须**完全一致**（导航的切片高度、重力方向
   都从它来），且 `livox_scan` 跟着雷达那一支走；
3. `sensor_scan_generation` 直接发 `odom -> gimbal_yaw`（`publish_robot_base_tf`），
   关节角语义因此变成"底盘相对云台"，`srm27_nav_protocol.gimbal_joint_sign` 必须是 +1.0，
   实车脚本必须把 `gimbal_is_root:=true` 传给 robot_state_publisher。

不启动任何节点：只展开 xacro、读 YAML、读脚本。
"""

import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
# <ws>/src/bringup/srm27_nav_bringup -> parents[2] = <ws>
WORKSPACE_ROOT = PACKAGE_ROOT.parents[2]
CONFIG_DIR = PACKAGE_ROOT / "config" / "real"
SCRIPTS_DIR = WORKSPACE_ROOT / "src" / "bringup" / "srm27_nav_tools" / "scripts"
REAL_PARAMS = CONFIG_DIR / "nav2_params_srm_minco_fakeyaw.yaml"
PROTOCOL_CONFIG = (
    WORKSPACE_ROOT / "src" / "controller" / "srm27_nav_protocol" / "config" / "srm27_nav_protocol.yaml"
)
REAL_SCRIPT = WORKSPACE_ROOT / "scripts" / "bringup" / "start_real_nav.sh"

#: 云台基座面相对地面（= URDF 的 chassis_top = 0.1504 + 0.2353/2）。
CHASSIS_TOP = 0.26805

sys.path.insert(0, str(SCRIPTS_DIR))


def _assert(condition, message):
    if not condition:
        raise AssertionError(message)


def _description(inverted):
    from srm_robot_description import build_description

    return build_description(
        str(REAL_PARAMS), "", "", gimbal_joint_type="revolute", gimbal_is_root=inverted
    )


def _tree(xml_text):
    robot = ET.fromstring(xml_text)
    links = {link.get("name") for link in robot.findall("link")}
    joints = {}
    for joint in robot.findall("joint"):
        joints[joint.get("name")] = (
            joint.get("type"),
            joint.find("parent").get("link"),
            joint.find("child").get("link"),
            joint.find("origin").get("xyz"),
        )
    return links, joints


def test_default_tree_keeps_base_link_as_root():
    """默认方向必须与改造前一致：base_link 是根，关节是 base_link -> gimbal_yaw。"""
    _, joints = _tree(_description(False)[0])
    joint = joints["gimbal_yaw_joint"]
    _assert(joint[1] == "base_link" and joint[2] == "gimbal_yaw", f"默认方向错了: {joint}")
    # 云台在底盘上方 chassis_top。
    z = float(joint[3].split()[2])
    _assert(abs(z - CHASSIS_TOP) < 1e-6, f"默认方向的关节 z 应为 {CHASSIS_TOP}，实际 {z}")


def test_inverted_tree_puts_gimbal_yaw_at_the_root():
    """`gimbal_is_root` 打开后：gimbal_yaw 是根，base_link 挂在它下面（z 取反）。"""
    xml_text, _ = _description(True)
    links, joints = _tree(xml_text)
    children = {joint[2] for joint in joints.values()}
    roots = links - children
    _assert(roots == {"gimbal_yaw"}, f"反转后根必须只有 gimbal_yaw，实际 {sorted(roots)}")

    joint = joints["gimbal_yaw_joint"]
    _assert(joint[0] == "revolute", f"云台关节必须是 revolute（要跟 /joint_states）: {joint}")
    _assert(joint[1] == "gimbal_yaw" and joint[2] == "base_link",
            f"反转后关节必须是 gimbal_yaw -> base_link: {joint}")
    z = float(joint[3].split()[2])
    _assert(abs(z + CHASSIS_TOP) < 1e-6, f"反转后底盘应在云台基座面下方 -{CHASSIS_TOP}，实际 {z}")

    # 反转树里关节角是"底盘相对云台"，与下位机的 chassis_to_gimbal_yaw 同向。
    # 这也正是 srm27_nav_protocol 里 gimbal_joint_sign 必须 === +1.0 的原因。
    scan = joints["livox_scan_joint"]
    _assert(scan[1] == "gimbal_yaw",
            f"反转树里 livox_scan 必须挂在 gimbal_yaw（雷达就在云台上）: {scan}")


def test_dongshao_real_driver_axes():
    import math
    from srm_robot_description import build_description, gravity_from_mounting, lidar_mounting
    from srm27_robot_description import load_geometry

    for mode in ('normal', 'passage'):
        sim = load_geometry(model='dongshao', dongshao_mode=mode)['lidar']
        assert abs(sim['rpy'][1] - math.pi / 8) < 1e-6
        for inverted in (False, True):
            xml, mount = build_description(str(CONFIG_DIR / 'mapping_params.yaml'), '', '',
                                           robot_model='dongshao', dongshao_mode=mode,
                                           gimbal_is_root=inverted)
            robot = ET.fromstring(xml)
            big = lidar_mounting(robot, 'base_link', 'gimbal_yaw')['xyz']
            small = lidar_mounting(robot, 'base_link', 'small_yaw')['xyz']
            offset = [s - b for s, b in zip(small, big)]
            assert abs(mount['rpy'][2] - math.atan2(offset[1], offset[0])) < 1e-6
            assert math.dist(mount['xyz'], sim['xyz']) < 1e-6
            up = [-g / 9.81 for g in gravity_from_mounting(mount['rpy'])]
            assert math.dist(up, [-0.021, -0.412, 0.908]) < 0.05


def test_legacy_and_cos_extrinsics():
    import os
    from unittest.mock import patch
    from srm27_robot_description import load_geometry, yaw_origin
    from srm27_robot_description.model_builder import build_urdf, build_sdf
    from srm_robot_description import lidar_mounting

    for model, height, pivot in (("legacy", 0.346388, 0.26805), ("cos", 0.208768, 0.07335)):
        with patch.dict(os.environ, SRM27_ROBOT_MODEL=model):
            geometry = load_geometry()
            assert abs(yaw_origin(geometry)[2] - pivot) < 1e-9
            sdf = ET.fromstring(build_sdf()).find("model")
            assert float(sdf.find("joint[@name='gimbal_yaw_joint']/pose").text.split()[2]) == yaw_origin(geometry)[2]
            sim = ET.fromstring(build_urdf(gimbal_is_root=True, gimbal_axis_sign=-1))
            mount = lidar_mounting(sim, "base_link", "front_mid360")
            assert abs(mount["xyz"][2] - height) < 1e-9
            for inverted in (False, True):
                xml, real = _description(inverted)
                links, joints = _tree(xml)
                assert "livox_imu" in links and "front_mid360" not in links
                assert joints["wheel_front_left_joint"][0] == "fixed"
                assert abs(real["xyz"][2] - height) < 1e-9
                assert abs(real["rpy"][0] + mount["rpy"][0]) < 1e-9
                assert abs(real["rpy"][2] - mount["rpy"][2]) < 1e-9


def test_simulation_cos_geometry_is_shared_by_urdf_and_sdf():
    from srm27_robot_description import get_geometry_file, load_geometry
    from srm27_robot_description.model_builder import build_sdf, build_urdf

    geometry = load_geometry(model="cos")
    assert Path(get_geometry_file("cos")).name == "srm27_sentry_cos_geometry.yaml"
    urdf = ET.fromstring(build_urdf(geometry, gimbal_is_root=True, gimbal_axis_sign=-1.0))
    sdf = ET.fromstring(build_sdf(geometry)).find("model")
    for name, position in geometry["wheel"]["positions"].items():
        query = f"joint[@name='wheel_{name}_joint']"
        sdf_pose = sdf.find(f"{query}/pose").text.split()
        urdf_pose = urdf.find(f"{query}/origin").get("xyz").split()
        assert list(map(float, sdf_pose[:3])) == list(map(float, urdf_pose)) == position
    yaw_height = float(sdf.find("joint[@name='gimbal_yaw_joint']/pose").text.split()[2])
    assert yaw_height == 0.07335
    assert float(urdf.find("joint[@name='gimbal_yaw_joint']/origin").get("xyz").split()[2]) == -yaw_height
    sensor = sdf.find("link[@name='front_mid360']/sensor[@type='gpu_lidar']")
    scan = urdf.find("joint[@name='front_mid360_to_scan']/origin")
    assert sensor.findtext("ignition_frame_id") == "front_mid360_scan"
    assert float(sensor.findtext("pose").split()[2]) == float(scan.get("xyz").split()[2]) == 0.03
    # 两套 IMU 都按车模生成三轴噪声与上电零偏。
    for name, values in (("front_mid360_imu", geometry["lidar"]["imu"]),
                         ("chassis_imu", geometry["imu"])):
        imu = sdf.find(f".//sensor[@name='{name}']")
        assert float(imu.findtext("update_rate")) == values["update_rate"]
        for kind in ("angular_velocity", "linear_acceleration"):
            for axis in ("x", "y", "z"):
                noise = imu.find(f"imu/{kind}/{axis}/noise")
                assert noise.get("type") == "gaussian"
                for key in ("stddev", "bias_stddev"):
                    assert float(noise.findtext(key)) == values[kind][key] > 0.0
    velocity = sdf.find("plugin[@filename='libsrm_velocity_system.so']")
    assert float(velocity.findtext("actuation_delay")) == geometry["control"]["sim_actuation_delay"]
    assert float(velocity.findtext("braking_deceleration")) == geometry["control"]["sim_braking_deceleration"]
    for model in (urdf, sdf):
        assert model.find("link[@name='gimbal_yaw']/collision") is None
        assert model.find("link[@name='gimbal_yaw']/visual") is not None
    collider = sdf.find("link[@name='base_link']/collision[@name='chassis_collision']")
    filename = collider.findtext("geometry/mesh/uri")
    assert urdf.find("link[@name='base_link']/collision/geometry/mesh").get("filename").endswith(
        geometry["chassis"]["collision_mesh"])
    stl = Path(filename.removeprefix("file://")).read_bytes()
    upper_z = max(max(face[5], face[8], face[11])
                  for face in struct.iter_unpack("<12fH", stl[84:]))
    upper_z += float(collider.findtext("pose").split()[2])
    assert abs(upper_z - geometry["collision"]["overall_height"]) < 1e-6
    assert upper_z < geometry["collision"]["terrain_vehicle_height"] < 0.2495


def test_launch_string_flags_are_parsed_as_booleans():
    """launch 传进来的是**字符串**：`"false"` 不能被当成真值（2026-11-09 建图事故）。

    `LaunchConfiguration(...).perform(context)` 一律返回 str，`if gimbal_is_root:` 对
    非空字符串恒为真 —— 于是默认不反转树的建图链路也被反转：`base_link` 同时有
    `odom` 和 `gimbal_yaw` 两个父节点，雷达子树从 `odom` 断开，`pointcloud_to_laserscan`
    取不到 `odom -> livox_scan`，结果没有 `/scan`、没有 `/map`，RViz 全空。
    """
    from srm_robot_description import as_bool, build_description

    for text in ("false", "False", "FALSE", "0", "no", "off", ""):
        _assert(as_bool(text) is False, f"{text!r} 应解析为 False")
    for text in ("true", "True", "1", "yes", "on"):
        _assert(as_bool(text) is True, f"{text!r} 应解析为 True")
    _assert(as_bool(True) is True and as_bool(False) is False, "bool 应原样返回")
    try:
        as_bool("maybe")
    except ValueError:
        pass
    else:
        raise AssertionError("无法解析的字符串应该报错，而不是静默取真")

    # 关键：字符串 "false" 必须产出**原方向**的树（根 = base_link）。
    xml_text, _ = build_description(
        str(REAL_PARAMS), "", "", gimbal_joint_type="revolute", gimbal_is_root="false"
    )
    links, joints = _tree(xml_text)
    children = {joint[2] for joint in joints.values()}
    roots = links - children
    _assert(roots == {"base_link"}, f'gimbal_is_root="false" 时根应是 base_link，实际 {sorted(roots)}')
    joint = joints["gimbal_yaw_joint"]
    _assert(joint[1] == "base_link" and joint[2] == "gimbal_yaw",
            f'gimbal_is_root="false" 时关节应是 base_link -> gimbal_yaw: {joint}')


def test_lidar_mounting_is_identical_in_both_directions():
    """安装位姿（base_link <- 雷达）与切片系高度不能因为换方向而变。"""
    _, mounting_default = _description(False)
    _, mounting_inverted = _description(True)
    for key in ("xyz", "rpy"):
        for left, right in zip(mounting_default[key], mounting_inverted[key]):
            _assert(abs(left - right) < 1e-9,
                    f"{key} 换方向后变了: {mounting_default[key]} vs {mounting_inverted[key]}")
    # 雷达在 base_link 上方 0.346 m（地面=0 口径）。
    _assert(abs(mounting_inverted["xyz"][2] - 0.346388) < 1e-5,
            f"雷达高度解析错了: {mounting_inverted['xyz']}")


def test_real_chain_publishes_the_robot_base_tf():
    """实车必须由 sensor_scan_generation 直接发 odom->gimbal_yaw，且不再发 odom->base_link。"""
    import yaml

    cfg = yaml.safe_load(REAL_PARAMS.read_text())
    scan = cfg["sensor_scan_generation"]["ros__parameters"]
    _assert(scan["robot_base_frame"] == "gimbal_yaw", scan["robot_base_frame"])
    _assert(scan["publish_robot_base_tf"] is True,
            "实车必须打开 publish_robot_base_tf，否则 odom->gimbal_yaw 还要绕 base_link")
    _assert(scan["base_frame"] == "base_link",
            "base_frame 仍要写 base_link（关节角链路、文档与仿真对照都用它）")
    _assert(scan.get("cache_robot_base_transform") is True,
            "固定外参必须缓存（方案 §4.1.1）")


def test_real_script_selects_tree_direction_for_the_active_chain():
    """仅 fakeyaw 链反转 TF 树，base_link 里程计链保持原方向。"""
    text = REAL_SCRIPT.read_text()
    _assert('if [ "$MINCO_FAKEYAW_CHAIN" = "1" ]; then' in text,
            "实车脚本未按 fakeyaw 链选择 TF 树方向")
    _assert('gimbal_is_root:=true' in text and 'gimbal_is_root:=false' in text,
            "fakeyaw 链与 base_link 里程计链必须分别设置 true/false")
    _assert("gimbal_joint_type:=revolute" in text, "云台必须仍按真关节处理（/joint_states）")


def test_joint_sign_matches_the_inverted_tree():
    """反转树里关节角 = 底盘相对云台，符号必须 +1.0（原来的 -1.0 会让底盘反向转）。"""
    import yaml

    cfg = yaml.safe_load(PROTOCOL_CONFIG.read_text())
    # 顶层键是节点名（/srm27_nav_protocol），参数在 ros__parameters 下。
    node = next(iter(cfg.values()))["ros__parameters"]
    _assert(abs(float(node["gimbal_joint_sign"]) - 1.0) < 1e-9,
            f"树反转后 gimbal_joint_sign 必须是 +1.0，实际 {node['gimbal_joint_sign']}")
    _assert(node.get("gimbal_yaw_rate_topic") == "gimbal_yaw_rate",
            "协议里应有云台陀螺仪转速话题 gimbal_yaw_rate（yaw 外推的 gimbal_rate 源）")
    _assert("gimbal_yaw_rate_enc_topic" not in node,
            "编码器转速不该单独回传：它就是 chassis_to_gimbal_yaw 的变化率")


def _run_all():
    failures = 0
    for name, function in sorted(globals().items()):
        if not name.startswith("test_") or not callable(function):
            continue
        try:
            function()
        except Exception as error:  # noqa: BLE001 - 测试入口需要报告任意失败
            failures += 1
            print(f"FAIL {name}: {error!r}")
        else:
            print(f"PASS {name}")
    return failures


if __name__ == "__main__":
    sys.exit(1 if _run_all() else 0)
