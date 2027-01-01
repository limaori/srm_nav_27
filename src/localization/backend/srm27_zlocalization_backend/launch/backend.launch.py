"""启动定位后端，并应用配置、地图和可视化选项。"""

import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 解析启动参数中的布尔值并拒绝非法输入。
def launch_bool(value):
    if str(value).lower() not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
        raise ValueError(f'Invalid boolean: {value}')
    return str(value).lower() in ('true', '1', 'yes', 'on')


# 递归合并配置映射，以覆盖值替换对应叶参数。
def merge(base, overrides):
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def _check_keys(node, path, prefix='', seen=None):
    """在 YAML 构造字典（覆盖同名键）之前检查每一层，别修改全局 SafeLoader。"""
    if seen is None:
        seen = set()
    if node in seen:
        return
    seen.add(node)
    if isinstance(node, yaml.SequenceNode):
        for i, child in enumerate(node.value):
            _check_keys(child, path, f'{prefix}[{i}]', seen)
    elif isinstance(node, yaml.MappingNode):
        lines = {}
        for key, value in node.value:
            line = key.start_mark.line + 1
            if not isinstance(key, yaml.ScalarNode) or key.tag != 'tag:yaml.org,2002:str':
                raise ValueError(f'{path}:{line}: parameter key must be a string')
            name = f'{prefix}.{key.value}' if prefix else key.value
            if key.value in lines:
                raise ValueError(f'{path}:{line}: duplicate key {name} '
                                 f'(first defined at line {lines[key.value]})')
            lines[key.value] = line
            _check_keys(value, path, name, seen)


# 读取单父继承配置并检查循环引用。
def load_params(path, ancestors=()):
    path = Path(path).resolve()
    if path in ancestors:
        raise ValueError(f'Configuration inheritance cycle: {path}')
    with path.open(encoding='utf-8') as stream:
        loader = yaml.SafeLoader(stream)
        try:
            root = loader.get_single_node()
            _check_keys(root, path)
            params = {} if root is None else loader.construct_document(root)
        finally:
            loader.dispose()
    if not isinstance(params, dict):
        raise ValueError(f'Configuration must be a mapping: {path}')
    parent = params.pop('extends', None)
    if parent:
        params = merge(load_params(path.parent / parent, ancestors=(*ancestors, path)), params)
    return params


# 校验运行期使用的目录参数，拒绝依赖进程工作目录的相对路径。
def require_absolute(label, value):
    if value and not os.path.isabs(value):
        raise ValueError(
            f'{label} must be an absolute path, got {value!r}; '
            'a relative path would silently depend on the process working directory'
        )
    return value


def map_spawn_xy(source, params):
    """只读取 map 系车体出生点，忽略栅格 origin、仿真物理摆位和运行时 TF。"""
    path = Path(source).resolve()
    candidates = [path]
    if path.stem == path.parent.name:
        # 实测地图和 STEP 地图使用同名目录内的标定信息。
        candidates += [path.with_name('step_scene.yaml'), path.parent / 'simulation/sim.yaml']
    for candidate in candidates:
        if candidate != path and not candidate.is_file():
            continue
        data = yaml.safe_load(candidate.read_text(encoding='utf-8'))
        if not isinstance(data, dict):
            raise ValueError(f'{candidate} 不是有效的地图配置')
        if 'spawn' in data:
            xy = data['spawn']
            break
        if candidate.name == 'sim.yaml' or 'navigation_map' in data:
            goals = candidate.with_name('goals.json')
            if goals.is_file():
                points = yaml.safe_load(goals.read_text(encoding='utf-8'))
                if not isinstance(points, dict) or points.get('frame_id', 'map') != 'map':
                    raise ValueError(f'{goals} 需要使用 map 坐标系')
                if 'spawn' in points:
                    xy = points['spawn']
                    break
            if 'map_to_odom' in data:
                xy = data['map_to_odom']
                break
    else:
        match = params.get('match', {})
        hint = params.get('startup_hint', {})
        if 'spawn_xy' in match:
            xy = match['spawn_xy']
        elif hint.get('enabled'):
            xy = [hint.get('x'), hint.get('y')]
        else:
            raise ValueError(f'{source} 缺少出生点。请在原地图 YAML 写入 spawn: [x, y]，'
                             '或用 --zloc-start-hint 指定实测起点')
    if isinstance(xy, dict):
        xy = [xy.get('x'), xy.get('y')]
    if (not isinstance(xy, list) or len(xy) != 2 or
            not all(type(v) in (float, int) and math.isfinite(v) for v in xy)):
        raise ValueError(f'{path} 的出生点必须是有限的 map 系 [x, y]')
    return [float(v) for v in xy]


# 声明启动参数并构造节点启动描述。
def generate_launch_description():
    share = get_package_share_directory('srm27_zlocalization_backend')
    defaults = {
        'config_file': os.path.join(share, 'config', 'backend.yaml'),
        'use_sim_time': 'false',
        'rviz': 'false',
        'mode': 'config',
        # config 保留直接启动时显式 YAML / legacy mode 的语义；导航入口一律传 true/false。
        'prior_enabled': 'config',
        # 先验只在初始化时匹配一次；true/false 覆盖 YAML，config 沿用 YAML。
        'prior_initialization_only': 'config',
        'loop_enabled': 'config',
        'uwb_enabled': 'config',
        'prior_map': '',
        'spawn_source': '',  # 导航传入未修改的地图或配套场景，独立运行保留原配置。
        # 以下三项是迁入本工作区后新增的显式覆盖：同一份算法配置要同时服务仿真
        # （front_mid360）与实车（livox_imu），且轨迹/日志不允许落到进程 CWD 下。
        'sensor_frame': '',
        'odom_frame': '',
        'frontend_origin_x': '0.0', 'frontend_origin_y': '0.0', 'frontend_origin_yaw': '0.0',
        'trajectory_directory': ''
    }

    # 解析启动上下文，生成后端与可视化组件动作。
    def setup(context):
        args = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        params = load_params(args['config_file'])
        params.setdefault('match', {})['frontend_xyyaw'] = [
            float(args['frontend_origin_' + key]) for key in ('x', 'y', 'yaw')]
        if args['mode'] not in ('config', 'mapping', 'localization'):
            raise ValueError('mode must be config, mapping or localization')
        if args['mode'] != 'config':
            params.setdefault('prior_map', {})['enabled'] = args['mode'] == 'localization'
        for argument, section in (('prior_enabled', 'prior_map'),
                                  ('loop_enabled', 'loop'), ('uwb_enabled', 'uwb')):
            if args[argument] != 'config':
                params.setdefault(section, {})['enabled'] = launch_bool(args[argument])
        if args['prior_initialization_only'] != 'config':
            params.setdefault('prior_map', {})['initialization_only'] = launch_bool(
                args['prior_initialization_only'])
        if args['prior_map']:
            params.setdefault('prior_map', {})['directory'] = require_absolute(
                'prior_map', args['prior_map'])
        if args['sensor_frame']:
            params.setdefault('common', {})['sensor_frame'] = args['sensor_frame']
        if args['odom_frame']:
            params.setdefault('common', {})['odom_frame'] = args['odom_frame']
        if args['trajectory_directory']:
            params.setdefault('trajectory', {})['save_directory'] = require_absolute(
                'trajectory_directory', args['trajectory_directory'])
        prior = bool(params.get('prior_map', {}).get('enabled', False))
        prior_directory = params.get('prior_map', {}).get('directory', '')
        require_absolute('prior_map.directory', prior_directory)
        require_absolute(
            'trajectory.save_directory',
            params.get('trajectory', {}).get('save_directory', '')
        )
        if prior and (not prior_directory or not Path(prior_directory).is_dir()):
            raise ValueError(
                'Prior map does not exist; set prior_map:=/absolute/map or mode:=mapping'
            )
        if prior and args['spawn_source']:
            params['match']['spawn_xy'] = map_spawn_xy(args['spawn_source'], params)
        if launch_bool(args['rviz']):
            params.setdefault('visualization', {}).update(
                enabled=True,
                publish_prior_map=prior,
                publish_runtime_map=not prior,
                publish_map_axes=True,
                publish_paths=True,
                publish_debug_registration=True
            )
        actions = [
            Node(
                package='srm27_zlocalization_backend',
                executable='srm27_zlocalization_backend_node',
                name='backend_node',
                output='screen',
                parameters=[params, {'use_sim_time': launch_bool(args['use_sim_time'])}]
            )
        ]
        if launch_bool(args['rviz']):
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='backend_rviz',
                    parameters=[{'use_sim_time': launch_bool(args['use_sim_time'])}],
                    arguments=['-d', os.path.join(share, 'rviz', 'backend.rviz')],
                    remappings=[
                        (
                            '/backend_node/rviz_map',
                            '/backend_node/prior_map' if prior else '/backend_node/runtime_map'
                        )
                    ]
                )
            )
        return actions

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
            OpaqueFunction(function=setup)
        ]
    )
