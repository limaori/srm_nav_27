"""按地图生成场内连续运动的老哨障碍车，不启动额外传感器。"""
from copy import deepcopy
from pathlib import Path
import os
import tempfile
import xml.etree.ElementTree as ET

from srm27_robot_description import load_geometry
from srm27_robot_description.model_builder import build_sdf

# (spawn, lower, upper, cruise m/s). Each rectangle is entirely on the floor,
# including clearance for the legacy chassis. The midline is x=6.30 m.
PROFILES = {
    'rmul_2027': [
        ((1.80, 6.20), (1.03, 5.30), (2.26, 6.95), 1.0),   # home west
        ((3.70, 1.65), (1.05, 1.05), (5.93, 2.55), 3.0),   # home south
        ((6.80, 3.70), (6.42, 1.90), (7.08, 5.56), 3.0),   # away centre
        ((8.65, 6.85), (6.43, 6.34), (11.50, 7.52), 3.0),  # away north
        ((11.10, 3.45), (10.42, 1.90), (11.58, 5.45), 1.0),  # away east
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
    seed = int(os.getenv('SRM27_OBSTACLE_SEED', '2700'))
    telemetry = os.getenv('SRM27_OBSTACLE_LOG_DIR')
    if telemetry:
        Path(telemetry).mkdir(parents=True, exist_ok=True)
    for i, (start, lower, upper, speed) in enumerate(PROFILES[profile]):
        model = deepcopy(template)
        model_name = f'random_obstacle_legacy_{i + 1}'
        model.set('name', model_name)
        ET.SubElement(model, 'pose').text = f'{start[0]} {start[1]} 0.002 0 0 0'
        plugin = ET.SubElement(world, 'plugin', {
            'filename': plugin_filename,
            'name': 'srm27::gazebo::systems::RandomObstacleSystem',
        })
        ET.SubElement(plugin, 'model').text = model_name
        ET.SubElement(plugin, 'seed').text = str(seed + i)
        ET.SubElement(plugin, 'speed').text = str(speed)
        for key, point in (('lower', lower), ('upper', upper)):
            ET.SubElement(plugin, key).text = f'{point[0]} {point[1]}'
        if telemetry:
            ET.SubElement(plugin, 'telemetry').text = str(Path(telemetry) / f'{model_name}.csv')
        world.append(model)
    descriptor, path = tempfile.mkstemp(prefix=f'{profile}_obstacles_', suffix='.sdf')
    os.close(descriptor)
    tree.write(path, encoding='unicode', xml_declaration=True)
    return Path(path)
