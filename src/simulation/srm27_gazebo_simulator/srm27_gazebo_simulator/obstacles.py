"""按地图生成场内连续运动的老哨障碍车，不启动额外传感器。"""
from copy import deepcopy
from pathlib import Path
import os
import tempfile
import xml.etree.ElementTree as ET

from srm27_robot_description import load_geometry
from srm27_robot_description.model_builder import build_sdf

PROFILES = {
    'rmul_2027': [
        # 避开洞哨出生点 (1.275, 4.425)。旧路线在 x=1.3 上穿过出生点，
        # 障碍车会在仿真开始时直接把自车顶离出生位姿，导致 waypoint2 的
        # 初始轨迹和过洞诊断失真。改到左侧第二条通道后仍保留慢速随机车。
        ((2.15, 1.4), (2.15, 5.8), 0.25, 0.65),
        ((5.5, 3.0), (5.5, 6.2), 0.35, 1.20),
        ((10.9, 2.0), (10.9, 7.3), 0.45, 1.50),
        ((2.5, 1.5), (6.2, 1.5), 0.30, 1.05),
    ],
}


def world_with_obstacles(world_sdf, profile):
    if profile not in PROFILES:
        raise ValueError(f'地图没有随机障碍配置 {profile}')
    tree = ET.parse(world_sdf)
    world = tree.getroot().find('world')
    for uri in world.iter('uri'):
        value = uri.text or ''
        if value and '://' not in value and not Path(value).is_absolute():
            uri.text = str((Path(world_sdf).parent / value).resolve())
    template = ET.fromstring(build_sdf(load_geometry(model='legacy'))).find('model')
    for parent in template.iter():
        for child in list(parent):
            if child.tag in ('sensor', 'plugin'):
                parent.remove(child)
    # 雷达 mask=1，自车默认 flags=2，障碍物加入可感知图层。
    for visual in template.iter('visual'):
        flags = visual.find('visibility_flags')
        if flags is None:
            flags = ET.SubElement(visual, 'visibility_flags')
        flags.text = '1'
    plugin_dir = next(
        (Path(item) for item in os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '').split(os.pathsep)
         if item and (Path(item) / 'libsrm_random_obstacle_system.so').is_file()),
        None,
    )
    plugin_filename = str(plugin_dir / 'libsrm_random_obstacle_system.so') if plugin_dir else \
        'libsrm_random_obstacle_system.so'
    for i, (start, end, slow, fast) in enumerate(PROFILES[profile]):
        model = deepcopy(template)
        model_name = f'random_obstacle_legacy_{i + 1}'
        model.set('name', model_name)
        ET.SubElement(model, 'pose').text = f'{start[0]} {start[1]} 0.002 0 0 0'
        plugin = ET.SubElement(world, 'plugin', {
            'filename': plugin_filename,
            'name': 'srm27::gazebo::systems::RandomObstacleSystem',
        })
        ET.SubElement(plugin, 'model').text = model_name
        ET.SubElement(plugin, 'seed').text = str(2700 + i)
        ET.SubElement(plugin, 'min_speed').text = str(slow)
        ET.SubElement(plugin, 'max_speed').text = str(fast)
        for point in (start, end):
            ET.SubElement(plugin, 'point').text = f'{point[0]} {point[1]}'
        world.append(model)
    descriptor, path = tempfile.mkstemp(prefix=f'{profile}_obstacles_', suffix='.sdf')
    os.close(descriptor)
    tree.write(path, encoding='unicode', xml_declaration=True)
    return Path(path)
