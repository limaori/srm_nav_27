"""按地图和运动配置生成五辆老哨障碍车，不启动额外传感器。"""
from copy import deepcopy
import math
from pathlib import Path
import os
import tempfile
import xml.etree.ElementTree as ET

# (spawn, lower, upper, cruise m/s). Each rectangle is entirely on the floor,
# including clearance for the legacy chassis. Midlines are x=6.30 and 14.00 m.
PROFILES = {
    'rmul_2027': [
        ((1.80, 5.60), (1.03, 4.70), (2.26, 6.35), 1.0),   # home west
        ((3.70, 1.65), (1.05, 1.05), (5.93, 2.55), 3.0),   # home south
        ((6.80, 3.70), (6.42, 1.90), (7.08, 5.56), 3.0),   # away centre
        ((8.65, 6.85), (6.43, 6.34), (11.50, 7.52), 3.0),  # away north
        ((11.10, 3.45), (10.42, 1.90), (11.58, 5.45), 1.0),  # away east
    ],
    'rmuc_2027': [
        ((2.25, 3.70), (1.50, 1.05), (2.90, 6.30), 1.0),     # home west
        ((6.45, 10.0), (3.85, 9.62), (8.75, 10.38), 3.0),    # home north
        ((21.6, 6.03), (19.25, 5.60), (24.10, 6.40), 3.0),   # away south
        ((25.8, 12.7), (25.15, 9.80), (26.40, 15.15), 3.0),  # away east
        ((19.5, 11.3), (18.90, 10.52), (20.20, 12.08), 1.0), # away north
    ],
}


# Keep the original layout and seeded sampling available for historical runs.
# The new layouts also change which corridors carry fast and slow traffic.
OBSTACLE_PROFILES = {
    'classic': PROFILES,
    'patrol': {
        'rmul_2027': [
            ((1.10, 3.55), (0.96, 3.40), (2.18, 6.16), 1.0),
            ((1.68, 2.30), (1.28, 0.98), (5.52, 2.50), 3.0),
            ((7.04, 1.50), (6.43, 1.19), (7.16, 4.97), 3.0),
            ((9.95, 7.35), (6.52, 6.14), (10.30, 7.58), 3.0),
            ((10.56, 5.03), (10.42, 2.75), (11.57, 5.28), 1.0),
        ],
        'rmuc_2027': [
            ((4.40, 10.27), (3.84, 9.60), (8.44, 10.43), 1.0),
            ((2.68, 5.96), (1.52, 1.25), (2.94, 6.26), 3.0),
            ((19.80, 5.73), (19.42, 5.53), (23.90, 6.44), 3.0),
            ((23.18, 10.29), (19.65, 9.57), (23.58, 10.49), 3.0),
            ((26.02, 14.05), (25.32, 10.20), (26.32, 14.87), 1.0),
        ],
    },
    'wander': {
        'rmul_2027': [
            ((5.13, 1.40), (1.15, 1.00), (5.50, 2.52), 1.0),
            ((1.40, 4.30), (1.02, 3.48), (2.18, 6.18), 3.0),
            ((10.95, 4.40), (10.45, 1.94), (11.54, 5.26), 3.0),
            ((6.84, 2.55), (6.41, 1.56), (7.16, 5.54), 3.0),
            ((7.45, 7.14), (6.51, 6.45), (11.46, 7.55), 1.0),
        ],
        'rmuc_2027': [
            ((4.31, 6.92), (3.73, 5.87), (4.82, 7.03), 1.0),
            ((5.85, 10.16), (4.36, 9.56), (8.56, 10.44), 3.0),
            # A 1 mm seam at y=9.46 catches the wheels on diagonal crossings.
            ((19.56, 10.75), (19.36, 9.84), (20.11, 12.18), 3.0),
            ((20.67, 5.93), (19.48, 5.57), (23.41, 6.45), 3.0),
            ((25.22, 11.43), (25.12, 10.39), (26.38, 14.51), 1.0),
        ],
    },
    'stop_go': {
        'rmul_2027': [
            ((2.06, 4.95), (1.15, 3.49), (2.20, 6.33), 1.0),
            ((4.76, 2.22), (2.64, 1.10), (5.56, 2.45), 3.0),
            ((9.43, 6.63), (7.00, 6.33), (11.56, 7.52), 3.0),
            ((11.34, 2.35), (10.49, 2.02), (11.55, 5.44), 3.0),
            ((6.66, 3.07), (6.49, 1.09), (7.12, 3.53), 1.0),
        ],
        'rmuc_2027': [
            ((2.06, 5.72), (1.37, 3.84), (2.70, 6.13), 1.0),
            ((7.12, 6.12), (3.88, 5.60), (8.24, 6.41), 3.0),
            ((21.72, 6.23), (19.80, 5.55), (23.66, 6.44), 3.0),
            ((25.98, 10.75), (25.30, 10.05), (26.32, 14.64), 3.0),
            ((19.92, 9.82), (19.32, 9.61), (20.21, 12.10), 1.0),
        ],
    },
}


def world_with_obstacles(world_sdf, profile, obstacle_profile='classic'):
    if obstacle_profile not in OBSTACLE_PROFILES:
        raise ValueError(f'未知障碍车配置 {obstacle_profile}')
    layouts = OBSTACLE_PROFILES[obstacle_profile]
    if profile not in layouts:
        raise ValueError(f'地图没有随机障碍配置 {profile}')
    seed = int(os.getenv('SRM27_OBSTACLE_SEED', '2700'))
    if not 0 <= seed <= 2**32 - len(layouts[profile]):
        raise ValueError('首车种子越界，五辆车需要连续的无符号 32 位种子')
    # Keep the layout table usable in offline telemetry checks without ROS/xacro.
    from srm27_robot_description import load_geometry
    from srm27_robot_description.model_builder import build_sdf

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
    telemetry = os.getenv('SRM27_OBSTACLE_LOG_DIR')
    if telemetry:
        Path(telemetry).mkdir(parents=True, exist_ok=True)
    for i, (start, lower, upper, speed) in enumerate(layouts[profile]):
        model = deepcopy(template)
        model_name = f'random_obstacle_legacy_{i + 1}'
        model.set('name', model_name)
        # The RMUC carpet rises at 1.5 degrees from each boundary to the
        # centre ridge. No drive rectangle crosses that ridge or a step.
        slope = height = 0.
        if profile == 'rmuc_2027':
            slope = math.copysign(.02619, 8.0015 - start[1])
            height = abs(slope) * min(start[1], 16.003 - start[1])
        ET.SubElement(model, 'pose').text = (
            f'{start[0]} {start[1]} {height + .002} {math.atan(slope)} 0 0')
        plugin = ET.SubElement(world, 'plugin', {
            'filename': plugin_filename,
            'name': 'srm27::gazebo::systems::RandomObstacleSystem',
        })
        ET.SubElement(plugin, 'model').text = model_name
        ET.SubElement(plugin, 'seed').text = str(seed + i)
        ET.SubElement(plugin, 'motion').text = obstacle_profile
        ET.SubElement(plugin, 'speed').text = str(speed)
        ET.SubElement(plugin, 'ground_slope_y').text = str(slope)
        for key, point in (('lower', lower), ('upper', upper)):
            ET.SubElement(plugin, key).text = f'{point[0]} {point[1]}'
        if telemetry:
            ET.SubElement(plugin, 'telemetry').text = str(Path(telemetry) / f'{model_name}.csv')
        world.append(model)
    descriptor, path = tempfile.mkstemp(prefix=f'{profile}_obstacles_', suffix='.sdf')
    os.close(descriptor)
    tree.write(path, encoding='unicode', xml_declaration=True)
    return Path(path)
