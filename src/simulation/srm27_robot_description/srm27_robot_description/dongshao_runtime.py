"""Dongshao CAD geometry adapted to the shared navigation frame contract.

The runtime gimbal frame is chassis-aligned at its initial position. A fixed
CAD frame retains the STEP bearing orientation. Poses are model presets only.
"""

from copy import deepcopy
from functools import lru_cache
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml

from srm27_robot_description import get_share_directory

MODES = ('normal', 'passage')


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    t = np.eye(4)
    t[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                  [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = xyz
    return t


def pose(t):
    r = t[:3, :3]
    return t[:3, 3].tolist(), [math.atan2(r[2, 1], r[2, 2]),
                            math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0])),
                            math.atan2(r[1, 0], r[0, 0])]


def vector(values):
    return ' '.join(f'{float(v):.12g}' for v in values)


@lru_cache(maxsize=64)
def vertices(filename):
    """Read binary STL vertices without introducing a CAD runtime dependency."""
    path = Path(get_share_directory()) / 'meshes' / filename
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    triangles = np.frombuffer(data, dtype=np.dtype([
        ('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]),
        count=count, offset=84)
    return triangles['vertices'].reshape(-1, 3).astype(float)


def joint_transform(joint, angle=0.0):
    t = transform(joint['xyz'], joint['rpy'])
    if angle:
        axis = np.asarray(joint['axis'], dtype=float)
        axis /= np.linalg.norm(axis)
        x, y, z = axis
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        q = np.eye(4)
        q[:3, :3] += math.sin(angle)*k + (1-math.cos(angle))*(k @ k)
        t = t @ q
    return t


def cad_transforms(cad, positions):
    frames = {'base_link': np.eye(4)}
    pending = dict(cad['joints'])
    while pending:
        ready = [name for name, joint in pending.items() if joint['parent'] in frames]
        if not ready:
            raise ValueError('Dongshao CAD joint tree is disconnected')
        for name in ready:
            joint = pending.pop(name)
            frames[joint['child']] = frames[joint['parent']] @ joint_transform(
                joint, positions.get(name + '_joint', 0.0))
    return frames


def adapt_geometry(cad, mode):
    if mode not in MODES:
        raise ValueError(f'洞哨姿态只能是 normal 或 passage，收到 {mode!r}')
    share = Path(get_share_directory())
    with (share / 'config/srm27_sentry_dong_modes.yaml').open() as handle:
        modes = yaml.safe_load(handle)
        selected = modes[mode]
    with (share / 'config/srm27_sentry_cos_geometry.yaml').open() as handle:
        config = yaml.safe_load(handle)
    positions = selected['positions']
    frames = cad_transforms(cad, positions)
    pivot = np.array(cad['joints']['gimbal_yaw']['xyz'])
    clouds = []
    swept_radius = 0.0
    mesh_swept_radius = 0.0
    # 压头过程中两个 pitch 独立运动。将各段臂长与末端网格到关节的
    # 最大三维距离相加，覆盖过渡中的任意角度，避免只检查两个端点。
    pitch_radius = 0.0
    pitch_origin_radius = sum(np.linalg.norm(cad['joints'][joint]['xyz'][:2])
                              for joint in ('gimbal_yaw', 'small_yaw', 'big_pitch'))
    pitch_arm = np.linalg.norm(cad['joints']['small_pitch']['xyz'])
    for name, link in cad['links'].items():
        points = np.concatenate([vertices(v['mesh']) for v in link['visuals']])
        world = points @ frames[name][:3, :3].T + frames[name][:3, 3]
        clouds.append(world)
        # Full-turn radius is conservative for the restricted passage posture too.
        radius = (np.linalg.norm(world[:, :2], axis=1).max() if name == 'base_link' or name.startswith('wheel_')
                  else np.linalg.norm(world[:, :2] - pivot[:2], axis=1).max() + np.linalg.norm(pivot[:2]))
        swept_radius = max(swept_radius, float(radius))
        # Include both rendered and simulated collision geometry. Rotation about
        # the yaw bearing is bounded with the triangle inequality, so this
        # circle covers every bearing angle without the extra AABB corners.
        collision_points = vertices(link['collision_mesh'])
        collision_world = collision_points @ frames[name][:3, :3].T + frames[name][:3, 3]
        mesh_world = np.concatenate((world[:, :2], collision_world[:, :2]))
        mesh_radius = (np.linalg.norm(mesh_world, axis=1).max()
                       if name == 'base_link' or name.startswith('wheel_')
                       else np.linalg.norm(mesh_world - pivot[:2], axis=1).max()
                       + np.linalg.norm(pivot[:2]))
        mesh_swept_radius = max(mesh_swept_radius, float(mesh_radius))
        if name in ('big_pitch', 'small_pitch', 'camera_link'):
            joint = 'big_pitch' if name == 'big_pitch' else 'small_pitch'
            reach = pitch_origin_radius + (pitch_arm if joint == 'small_pitch' else 0.0)
            for cloud in (world, collision_world):
                distance = np.linalg.norm(cloud - frames[joint][:3, 3], axis=1).max()
                pitch_radius = max(pitch_radius, reach + distance)
    all_points = np.concatenate(clouds)
    height = math.ceil(float(all_points[:, 2].max()) * 1000) / 1000
    base = cad['links']['base_link']
    lo, hi = np.array(base['bounds'])
    config.update(robot={'name': 'srm_sentry', 'base_link': 'base_link'},
                  cad_visuals=True, dongshao={'mode': mode, 'cad': deepcopy(cad),
                                             'positions': dict(positions), 'lowered': modes['passage']['positions']})
    config['chassis'].update(size_xy=(2*np.maximum(abs(lo[:2]), abs(hi[:2]))).tolist(),
        corner_cut_m=0.0, length=float(hi[2]-lo[2]), center_z=float((hi[2]+lo[2])/2),
        radius=float(np.linalg.norm(np.maximum(abs(lo[:2]), abs(hi[:2])))),
        collision_mesh=base['collision_mesh'], mass=base['mass_estimate_kg'])
    wheel = config['wheel']
    for name in wheel['positions']:
        joint = cad['joints']['wheel_' + name]
        wheel['positions'][name] = joint['xyz']
        wheel['axle_yaw'][name] = math.atan2(joint['axis'][1], joint['axis'][0])
    reference = cad['joints']['wheel_front_left']
    points = vertices(cad['links']['wheel_front_left']['collision_mesh'])
    axis = np.array(reference['axis'])
    axis /= np.linalg.norm(axis)
    axial = points @ axis
    wheel['width'] = float(axial.max()-axial.min())
    wheel['radius'] = float(np.linalg.norm(points-axial[:, None]*axis, axis=1).max())
    wheel['mass'] = cad['links']['wheel_front_left']['mass_estimate_kg']
    xyz, rpy = pose(frames['livox_frame'])
    # STEP uses +pitch. The stationary MID-360 reports (-.02, -.41, .91) g.
    # Rotate driver axes about local Z, keeping the CAD mount and tilt axis.
    _, real_rpy = pose(frames['livox_frame'] @ transform(rpy=(0, 0, -math.pi / 2)))
    config['lidar'].update(xyz=xyz, rpy=rpy, real_rpy=real_rpy, scan_offset_z=0.0)
    config['yaw_envelope'].update(origin_xyz=pivot.tolist(), collision_enabled=False,
                                  movable=True, mass=cad['links']['gimbal_yaw']['mass_estimate_kg'])
    # Rear edge leads: the midpoint between both rear wheels points down the lane.
    forward_yaw = math.pi if mode == 'passage' else 0.0
    footprint = all_points[:, :2] @ transform(rpy=(0, 0, forward_yaw))[:2, :2]
    # Enclose the complete lowered assembly, including the sensor and cameras.
    passage_size = (2*np.maximum(abs(footprint.min(axis=0)),
                                abs(footprint.max(axis=0)))).tolist()
    # Positive means the base travels left of the lane centre. Keep the
    # original base-centred radius for unrestricted rotation outside the lane.
    radius = math.hypot(*passage_size) / 2
    offset = 0.0
    if mode == 'passage':
        low, high = float(footprint[:, 1].min()), float(footprint[:, 1].max())
        offset = -(low + high) / 2
        passage_size[1] = high - low
    config['collision'].update(overall_height=height, terrain_vehicle_height=height,
        mesh_swept_radius=math.ceil(mesh_swept_radius*1000)/1000,
        passage_turn_radius=math.ceil(max(pitch_radius, mesh_swept_radius)*1000)/1000,
        envelope_radius=math.ceil(max(swept_radius,
            float(np.linalg.norm(np.maximum(abs(lo[:2]), abs(hi[:2])))),
            radius)*1000)/1000,
        passage_size_xy=passage_size, passage_forward_yaw=forward_yaw,
        passage_lateral_offset=offset)
    config['calibration_notice'] = ('洞哨 CAD 相对姿态与安装外参未做编码器、光学中心标定；'
        '质量、惯量、摩擦与动力学使用估计值。过洞大 yaw 范围未知，运行模型保持截图角度。')
    return config


def set_origin(element, t):
    origin = element.find('origin')
    if origin is None:
        origin = ET.SubElement(element, 'origin')
    xyz, rpy = pose(t)
    origin.set('xyz', vector(xyz))
    origin.set('rpy', vector(rpy))


def _fix(joint):
    joint.set('type', 'fixed')
    for child in list(joint):
        if child.tag not in ('parent', 'child', 'origin'):
            joint.remove(child)


def build_runtime_urdf(config, gimbal_is_root=False, gimbal_axis_sign=1.0, *,
                       real=False, lidar_link_name=None, gimbal_joint_type=None):
    """Retain CAD links, preset pitch angles and adapt the reversible yaw tree."""
    settings = config['dongshao']
    cad = settings['cad']
    positions = settings['positions']
    xml = xacro.process_file(str(Path(get_share_directory()) / 'urdf/srm27_sentry_dong.urdf.xacro'),
        mappings={'wheel_joint_type': 'fixed' if real else 'continuous',
                  'include_estimated_inertials': 'true',
                  'geometry_file': settings.get('geometry_file', str(Path(get_share_directory()) /
                      'config/srm27_sentry_dong_geometry.yaml'))}).toxml()
    robot = ET.fromstring(xml)
    robot.set('name', config['robot']['name'])
    # The controller interprets yaw q=0 as chassis-aligned. Keep the STEP basis
    # in a fixed child frame, so all physical geometry stays in its CAD position.
    structure = robot.find("link[@name='gimbal_yaw']")
    structure.set('name', 'gimbal_cad_frame')
    nav_gimbal = ET.SubElement(robot, 'link', name='gimbal_yaw')
    inertia = ET.SubElement(nav_gimbal, 'inertial')
    ET.SubElement(inertia, 'mass', value='0.001')
    ET.SubElement(inertia, 'inertia', ixx='1e-6', iyy='1e-6', izz='1e-6', ixy='0', ixz='0', iyz='0')
    for joint in robot.findall('joint'):
        if joint.find('parent').get('link') == 'gimbal_yaw':
            joint.find('parent').set('link', 'gimbal_cad_frame')
    fixed = ET.SubElement(robot, 'joint', name='gimbal_cad_frame_joint', type='fixed')
    ET.SubElement(fixed, 'parent', link='gimbal_yaw')
    ET.SubElement(fixed, 'child', link='gimbal_cad_frame')
    basis = transform(rpy=cad['joints']['gimbal_yaw']['rpy'])
    set_origin(fixed, basis)
    for name in ('big_pitch', 'small_pitch'):
        joint = robot.find(f"joint[@name='{name}_joint']")
        set_origin(joint, joint_transform(cad['joints'][name], positions[name + '_joint']))
        if real or settings['mode'] == 'passage':
            _fix(joint)
        else:
            limit = joint.find('limit')
            for key in ('lower', 'upper'):
                limit.set(key, str(float(limit.get(key)) - positions[name + '_joint']))
    _fix(robot.find("joint[@name='small_yaw_joint']"))
    yaw = robot.find("joint[@name='gimbal_yaw_joint']")
    pivot = np.array(cad['joints']['gimbal_yaw']['xyz'])
    yaw_preset = positions['gimbal_yaw_joint'] if settings['mode'] == 'passage' else 0.0
    if gimbal_is_root:
        # Reverse Rz(q) first, then translate by -pivot in the rotated frame.
        # An inverse-origin shortcut is incorrect when pivot x/y are nonzero.
        ET.SubElement(robot, 'link', name='chassis_yaw_pivot')
        yaw.find('parent').set('link', 'gimbal_yaw')
        yaw.find('child').set('link', 'chassis_yaw_pivot')
        set_origin(yaw, transform(rpy=(0, 0, -yaw_preset)))
        joint = ET.SubElement(robot, 'joint', name='chassis_yaw_pivot_joint', type='fixed')
        ET.SubElement(joint, 'parent', link='chassis_yaw_pivot')
        ET.SubElement(joint, 'child', link='base_link')
        set_origin(joint, transform(-pivot))
    else:
        yaw.find('child').set('link', 'gimbal_yaw')
        set_origin(yaw, transform(pivot) @ transform(rpy=(0, 0, yaw_preset)))
    yaw.find('axis').set('xyz', vector([0, 0, gimbal_axis_sign]))
    if settings['mode'] == 'passage' or gimbal_joint_type == 'fixed':
        _fix(yaw)
    name = lidar_link_name or config['lidar']['link_name']
    robot.find("link[@name='livox_frame']").set('name', name)
    lidar_joint = robot.find("joint[@name='livox_frame_joint']")
    lidar_joint.find('child').set('link', name)
    # Honour real launch overrides, expressed in chassis at runtime q=0.
    parent_t = transform(pivot) @ transform(rpy=(0, 0, yaw_preset)) @ basis
    set_origin(lidar_joint, np.linalg.inv(parent_t) @ transform(config['lidar']['xyz'], config['lidar']['rpy']))
    if real:
        # Mesh coordinates remain in the STEP basis.
        for shape in robot.find(f"link[@name='{name}']"):
            if shape.tag in ('visual', 'collision'):
                origin = shape.find('origin')
                attrs = origin.attrib if origin is not None else {}
                xyz, rpy = ([float(v) for v in attrs.get(k, '0 0 0').split()]
                            for k in ('xyz', 'rpy'))
                set_origin(shape, transform(rpy=(0, 0, math.pi / 2)) @ transform(xyz, rpy))
    if not real:
        ET.SubElement(robot, 'link', name=name + '_scan')
        scan = ET.SubElement(robot, 'joint', name=name + '_scan_joint', type='fixed')
        ET.SubElement(scan, 'parent', link=name)
        ET.SubElement(scan, 'child', link=name + '_scan')
    return ET.tostring(robot, encoding='unicode')


def adapt_sdf(scaffold, config):
    """Replace shared primitive geometry with the selected CAD rigid bodies.

    Shared sensor names, bridge topics and velocity plugins remain unchanged.
    """
    sdf = ET.fromstring(scaffold)
    sdf.set('version', '1.9')
    model = sdf.find('model')
    sensors = {link.get('name'): [deepcopy(s) for s in link.findall('sensor')]
               for link in model.findall('link')}
    for element in list(model):
        if element.tag in ('link', 'joint'):
            model.remove(element)
    robot = ET.fromstring(build_runtime_urdf(config, gimbal_is_root=False))
    parents = {j.find('child').get('link'): j for j in robot.findall('joint')}
    wheel = config['wheel']
    for link in robot.findall('link'):
        name = link.get('name')
        body = ET.SubElement(model, 'link', name=name)
        if name in parents:
            joint = parents[name]
            ET.SubElement(body, 'pose', relative_to=joint.get('name')).text = '0 0 0 0 0 0'
        for tag in ('inertial', 'visual', 'collision'):
            for i, original in enumerate(link.findall(tag)):
                element = deepcopy(original)
                if tag != 'inertial':
                    element.set('name', 'chassis_collision' if tag == 'collision' and name == 'base_link'
                                else f'{name}_{tag}_{i}')
                origin = element.find('origin')
                if origin is not None:
                    ET.SubElement(element, 'pose').text = origin.get('xyz', '0 0 0') + ' ' + origin.get('rpy', '0 0 0')
                    element.remove(origin)
                if tag == 'inertial':
                    for field in ('mass', 'inertia'):
                        item = element.find(field)
                        if field == 'mass':
                            item.text = item.attrib.pop('value')
                        else:
                            for key, value in list(item.attrib.items()):
                                ET.SubElement(item, key).text = value
                            item.attrib.clear()
                for mesh in element.findall('geometry/mesh'):
                    filename = mesh.attrib.pop('filename')
                    ET.SubElement(mesh, 'uri').text = str(Path(get_share_directory()) / filename.split('package://srm27_robot_description/')[1])
                material = element.find('material')
                if material is not None:
                    rgba = material.find('color').get('rgba')
                    material.clear()
                    ET.SubElement(material, 'ambient').text = rgba
                    ET.SubElement(material, 'diffuse').text = rgba
                if tag == 'visual':
                    ET.SubElement(element, 'visibility_flags').text = '2'
                if tag == 'collision' and name.startswith('wheel_'):
                    # Circular tread contact is much more stable than the CAD
                    # rollers' convex hull. Preserve the measured wheel axes.
                    geometry = element.find('geometry')
                    geometry.clear()
                    cylinder = ET.SubElement(geometry, 'cylinder')
                    ET.SubElement(cylinder, 'radius').text = str(wheel['radius'])
                    ET.SubElement(cylinder, 'length').text = str(wheel['width'])
                    axis_yaw = wheel['axle_yaw'][name.removeprefix('wheel_')]
                    ET.SubElement(element, 'pose').text = vector([0, 0, 0, -math.pi/2, 0, axis_yaw-math.pi/2])
                    ode = ET.SubElement(ET.SubElement(ET.SubElement(element, 'surface'), 'friction'), 'ode')
                    for coefficient in ('mu', 'mu2'):
                        ET.SubElement(ode, coefficient).text = str(wheel['mu'])
                body.append(element)
        if body.find('inertial') is None:
            inertia = ET.SubElement(body, 'inertial')
            ET.SubElement(inertia, 'mass').text = '0.001'
            tensor = ET.SubElement(inertia, 'inertia')
            for key, value in [('ixx', '1e-6'), ('iyy', '1e-6'), ('izz', '1e-6'), ('ixy', '0'), ('ixz', '0'), ('iyz', '0')]:
                ET.SubElement(tensor, key).text = value
        for sensor in sensors.get(name, []):
            body.append(sensor)
    for joint in robot.findall('joint'):
        kind = joint.get('type')
        element = ET.SubElement(model, 'joint', name=joint.get('name'), type='revolute' if kind == 'continuous' else kind)
        parent = joint.find('parent').get('link')
        ET.SubElement(element, 'parent').text = parent
        ET.SubElement(element, 'child').text = joint.find('child').get('link')
        origin = joint.find('origin')
        ET.SubElement(element, 'pose', relative_to=parent).text = (
            origin.get('xyz', '0 0 0') + ' ' + origin.get('rpy', '0 0 0') if origin is not None else '0 0 0 0 0 0')
        if kind != 'fixed':
            axis = ET.SubElement(element, 'axis')
            ET.SubElement(axis, 'xyz').text = joint.find('axis').get('xyz')
            limit = ET.SubElement(axis, 'limit')
            source = joint.find('limit')
            for key, default in [('lower', -1e16), ('upper', 1e16), ('effort', 10), ('velocity', 8)]:
                ET.SubElement(limit, key).text = source.get(key, str(default)) if source is not None else str(default)
    # Keep robot visuals invisible to its own simulated LiDAR.
    for ray in model.findall("link/sensor[@type='gpu_lidar']/ray"):
        ET.SubElement(ray, 'visibility_mask').text = '1'
    if config['dongshao']['mode'] == 'normal':
        settings = config['dongshao']
        names = ('big_pitch_joint', 'small_pitch_joint', 'gimbal_yaw_joint')
        for name in names:
            limit = model.find(f"joint[@name='{name}']/axis/limit")
            # Simulation position servos need sufficient holding torque under gravity.
            limit.find('effort').text = '100'
            limit.find('velocity').text = '6'
        driver = model.find('plugin[command_in_gimbal_frame]')
        ET.SubElement(driver, 'passage_angles').text = vector([
            settings['lowered'][name] - settings['positions'][name] for name in names])
    if config['dongshao']['mode'] == 'passage':
        for plugin in list(model.findall('plugin')):
            if plugin.find('joint_name') is not None and plugin.find('joint_name').text == 'gimbal_yaw_joint':
                model.remove(plugin)
            if plugin.find('command_in_gimbal_frame') is not None:
                ET.SubElement(plugin, 'gimbal_fixed_yaw').text = str(
                    config['dongshao']['positions']['gimbal_yaw_joint'])
            for key in ('gimbal_joint', 'gimbal_spin_rate', 'gimbal_external_driver'):
                field = plugin.find(key)
                if field is not None:
                    plugin.remove(field)
    return ET.tostring(sdf, encoding='unicode')
