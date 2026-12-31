#!/usr/bin/env python3
"""Offline checks of dongshao mesh provenance, frames and independent joints."""
import json
from pathlib import Path
import struct
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import xacro
import yaml

ROOT = Path(__file__).resolve().parents[2]
DESCRIPTION = ROOT / 'src/simulation/srm27_robot_description'
GEOMETRY = DESCRIPTION / 'config/srm27_sentry_dong_geometry.yaml'
sys.path.insert(0, str(DESCRIPTION))
from srm27_robot_description.dongshao_preview import preview_settings


def expanded(**arguments):
    arguments['geometry_file'] = str(GEOMETRY)
    return ET.fromstring(xacro.process_file(
        str(DESCRIPTION / 'urdf/srm27_sentry_dong.urdf.xacro'), mappings=arguments).toxml())


def forward_kinematics(robot, positions=None):
    transforms = {'base_link': np.eye(4)}
    pending = list(robot.findall('joint'))
    while pending:
        progress = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            if parent not in transforms:
                continue
            origin = joint.find('origin')
            tr = np.eye(4)
            tr[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            tr[:3, :3] = Rotation.from_euler(
                'xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            if joint.get('type') != 'fixed':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                angle = (positions or {}).get(joint.get('name'), 0.)
                tr[:3, :3] = tr[:3, :3] @ Rotation.from_rotvec(axis * angle).as_matrix()
            transforms[child] = transforms[parent] @ tr
            pending.remove(joint)
            progress = True
        if not progress:
            raise AssertionError('Disconnected or cyclic URDF tree')
    return transforms


class DongshaoDescriptionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = expanded()
        cls.geometry = yaml.safe_load(GEOMETRY.read_text())
        cls.manifest = json.loads((DESCRIPTION / 'meshes/sentry/dong/manifest.json').read_text())

    def test_plain_urdf_matches_xacro(self):
        stored = (DESCRIPTION / "urdf/srm27_sentry_dong.urdf").read_text()
        actual = ET.tostring(self.robot, encoding="unicode")
        self.assertEqual(ET.canonicalize(stored, strip_text=True),
                         ET.canonicalize(actual, strip_text=True))

    def test_tree_and_joint_types(self):
        links = {link.get('name') for link in self.robot.findall('link')}
        child_names = [joint.find('child').get('link') for joint in self.robot.findall('joint')]
        self.assertEqual(len(child_names), len(set(child_names)))
        self.assertEqual(links - set(child_names), {'base_link'})
        self.assertEqual(len(forward_kinematics(self.robot)), len(links))
        moving = {j.get('name'): j.get('type') for j in self.robot.findall('joint')
                  if j.get('type') != 'fixed'}
        self.assertEqual(moving, {'gimbal_yaw_joint': 'continuous', 'small_yaw_joint': 'revolute',
                                 'big_pitch_joint': 'revolute', 'small_pitch_joint': 'revolute'})
        for j in self.robot.findall('joint'):
            if j.get('type') != 'fixed':
                axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
                self.assertAlmostEqual(np.linalg.norm(axis), 1., places=8)

    def test_zero_pose_matches_step_assembly_and_revised_camera_mounts(self):
        poses = forward_kinematics(self.robot)
        assembly = self.manifest['assembled_link_poses']
        # The mesh manifest preserves the original assembly. The camera brackets
        # were adjusted after export (0aef409). Pin the revised parent-relative
        # transforms independently of the YAML used to generate both URDFs.
        mounts = {
            'camera_link': ('small_pitch', [.209413283, -.056323997, .010102988], [0., -.009523365, 0.]),
            'camera_aux_left_link': ('gimbal_yaw', [-.181183235, .188094134, .125], [0., 0., 2.397247037]),
            'camera_aux_right_link': ('gimbal_yaw', [-.181702296, -.187595513, .125], [0., 0., -2.400010276]),
        }
        self.assertTrue(mounts.keys() <= assembly.keys())
        for link, expected in assembly.items():
            if link in mounts:
                parent, xyz, rpy = mounts[link]
                mount = np.eye(4)
                mount[:3, 3] = xyz
                mount[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
                expected = assembly[parent] @ mount
            np.testing.assert_allclose(poses[link], expected, atol=3e-9, err_msg=link)
        self.assertIn('encoder offsets uncalibrated', self.geometry['coordinate_convention']['joint_zero'])

    def test_lidar_ignores_both_pitch_axes_and_small_yaw(self):
        zero = forward_kinematics(self.robot)
        for joint in ['big_pitch_joint', 'small_pitch_joint', 'small_yaw_joint']:
            moved = forward_kinematics(self.robot, {joint: .4})
            np.testing.assert_allclose(moved['livox_frame'], zero['livox_frame'], atol=1e-12)
            self.assertGreater(np.linalg.norm(moved['camera_link'] - zero['camera_link']), .1)
        # Every independent pitch also moves the head position, including its lever arm.
        for joint in ['big_pitch_joint', 'small_pitch_joint']:
            moved = forward_kinematics(self.robot, {joint: .4})
            self.assertGreater(np.linalg.norm(moved['camera_link'][:3, 3] - zero['camera_link'][:3, 3]), .02)

    def test_lidar_follows_big_yaw(self):
        zero = forward_kinematics(self.robot)
        moved = forward_kinematics(self.robot, {'gimbal_yaw_joint': .7})
        self.assertGreater(np.linalg.norm(moved['livox_frame'] - zero['livox_frame']), .1)
        np.testing.assert_allclose(
            np.linalg.inv(moved['gimbal_yaw']) @ moved['livox_frame'],
            np.linalg.inv(zero['gimbal_yaw']) @ zero['livox_frame'], atol=1e-12)

    def test_camera_optical_axes(self):
        poses = forward_kinematics(self.robot)
        for body in ['camera_link', 'camera_aux_left_link', 'camera_aux_right_link']:
            optical = body.replace('_link', '_optical_frame')
            relative = np.linalg.inv(poses[body]) @ poses[optical]
            # optical z forward == body x, optical x right == body -y, y down == -z
            np.testing.assert_allclose(relative[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12)

    def test_mesh_paths_units_and_finite_triangles(self):
        meshes = self.robot.findall('.//mesh')
        self.assertGreater(len(meshes), 20)
        for node in meshes:
            uri = node.get('filename')
            self.assertTrue(uri.startswith('package://srm27_robot_description/'))
            filename = DESCRIPTION / uri.split('package://srm27_robot_description/', 1)[1]
            raw = filename.read_bytes()
            count, = struct.unpack_from('<I', raw, 80)
            self.assertEqual(len(raw), 84 + count * 50)
            data = np.frombuffer(raw, dtype=[('values', '<f4', 12), ('attr', '<u2')], offset=84)
            self.assertTrue(np.isfinite(data['values']).all())
            self.assertLess(float(np.abs(data['values'][:, 3:]).max()), 1.)
        self.assertEqual(len(self.manifest['source_sha256']), 64)
        all_paths = [tuple(p['path']) for parts in self.manifest['parts'].values() for p in parts]
        self.assertEqual(len(all_paths), len(set(all_paths)))

    def test_c_board_mount_follows_terminal_head(self):
        paths = {tuple(part['path']): link for link, parts in self.manifest['parts'].items()
                 for part in parts}
        self.assertEqual(paths[(2, 113)], 'small_pitch')
        self.assertEqual(paths[(2, 113)], paths[(2, 120)])

    def test_mode_angles_and_pitch_holds(self):
        modes = yaml.safe_load((DESCRIPTION / 'config/srm27_sentry_dong_modes.yaml').read_text())
        for mode, expected in [('normal', [-1.299, 1.265]), ('passage', [.178, -.178])]:
            mappings, parameters, notice = preview_settings(modes, mode)
            for joint, angle in zip(['big_pitch_joint', 'small_pitch_joint'], expected):
                self.assertEqual(parameters[f'zeros.{joint}'], angle)
                self.assertEqual(parameters[f'dependent_joints.{joint}.offset'], angle)
                self.assertEqual(parameters[f'dependent_joints.{joint}.factor'], 0.)
            self.assertNotIn('dependent_joints.small_yaw_joint.parent', parameters)
            if mode == 'passage':
                self.assertEqual(parameters['held_positions.small_yaw_joint'], 0.)
            else:
                self.assertNotIn('held_positions.small_yaw_joint', parameters)
            model = expanded(**mappings)
            self.assertIsNone(model.find(".//mimic"))
            for joint in ['big_pitch_joint', 'small_pitch_joint', 'small_yaw_joint']:
                self.assertEqual(model.find(f"joint[@name='{joint}']").get('type'), 'revolute')
        mappings, parameters, notice = preview_settings(modes, 'normal')
        self.assertNotIn('dependent_joints.gimbal_yaw_joint.parent', parameters)
        self.assertEqual(expanded(**mappings).find("joint[@name='gimbal_yaw_joint']").get('type'),
                         'continuous')
        mappings, parameters, notice = preview_settings(modes, 'cad')
        self.assertFalse(any(key.startswith(('dependent_joints', 'held_positions')) for key in parameters))

    def test_passage_yaw_range_is_explicit(self):
        modes = yaml.safe_load((DESCRIPTION / 'config/srm27_sentry_dong_modes.yaml').read_text())
        mappings, parameters, notice = preview_settings(modes, 'passage')
        self.assertIsNone(modes['passage']['big_yaw_limits_rad'])
        self.assertEqual(parameters['dependent_joints.gimbal_yaw_joint.offset'], -.153)
        self.assertIn('unknown', notice)
        # Test values exercise the bounded variant and are not hardware limits.
        mappings, parameters, notice = preview_settings(modes, 'passage', '-0.2', '0.8')
        joint = expanded(**mappings).find("joint[@name='gimbal_yaw_joint']")
        self.assertEqual(joint.get('type'), 'revolute')
        self.assertEqual(float(joint.find('limit').get('lower')), -.2)
        self.assertEqual(float(joint.find('limit').get('upper')), .8)
        self.assertNotIn('dependent_joints.gimbal_yaw_joint.parent', parameters)
        self.assertEqual(parameters['held_positions.small_yaw_joint'], 0.)
        self.assertFalse(notice)
        for lower, upper in [('', '1'), ('nan', '1'), ('0.8', '0.2'), ('-4', '4'), ('0', '1')]:
            with self.subTest(lower=lower, upper=upper), self.assertRaises(ValueError):
                preview_settings(modes, 'passage', lower, upper)
        with self.assertRaises(ValueError):
            preview_settings(modes, 'normal', '-.2', '.8')

    def test_wheel_motion_and_optional_inertia(self):
        movable = expanded(wheel_joint_type='continuous', include_estimated_inertials='true')
        for j in movable.findall('joint'):
            if j.get('name').startswith('wheel_'):
                self.assertEqual(j.get('type'), 'continuous')
        for link in movable.findall('link'):
            if link.get('name') in self.geometry['links']:
                inertia = link.find('inertial/inertia')
                self.assertIsNotNone(inertia)
                self.assertGreater(float(inertia.get('ixx')), 0.)
        self.assertEqual(len(self.robot.findall('.//inertial')), 0)


if __name__ == '__main__':
    unittest.main()


def test_passage_turn_radius_covers_independent_pitch_motion():
    from srm27_robot_description import load_geometry
    from srm27_robot_description.dongshao_runtime import vertices

    normal = load_geometry(model='dongshao', dongshao_mode='normal')
    folded = load_geometry(model='dongshao', dongshao_mode='passage')
    radius = folded['collision']['passage_turn_radius']
    assert radius >= max(g['collision']['mesh_swept_radius'] for g in (normal, folded))
    assert radius < folded['collision']['envelope_radius']
    cad = folded['dongshao']['cad']
    robot = expanded()
    start, end = (g['dongshao']['positions'] for g in (normal, folded))
    # 两个关节分别先到位、同时运动到中途和端点。用独立的 URDF 正运动学核对。
    for big, small in ((0, 0), (0, 1), (1, 0), (0.5, 0.5), (1, 1)):
        positions = dict(end)
        for key, fraction in (('big_pitch_joint', big), ('small_pitch_joint', small)):
            positions[key] = start[key] + fraction * (end[key] - start[key])
        frames = forward_kinematics(robot, positions)
        for name in ('big_pitch', 'small_pitch', 'camera_link'):
            link = cad['links'][name]
            for mesh in [link['collision_mesh']] + [v['mesh'] for v in link['visuals']]:
                frame = frames[name]
                xy = vertices(mesh) @ frame[:2, :3].T + frame[:2, 3]
                assert np.linalg.norm(xy, axis=1).max() <= radius, (name, big, small)


def test_runtime_adapter_preserves_cad_fk_and_posture_locks():
    import math
    import xml.etree.ElementTree as ET
    import numpy as np
    from srm27_robot_description import load_geometry
    from srm27_robot_description.dongshao_runtime import cad_transforms, transform, vertices
    from srm27_robot_description.model_builder import build_sdf, build_urdf

    for mode in ('normal', 'passage'):
        geometry = load_geometry(model='dongshao', dongshao_mode=mode)
        cad = geometry['dongshao']['cad']
        positions = geometry['dongshao']['positions']
        expected = cad_transforms(cad, positions)
        for root in (False, True):
            robot = ET.fromstring(build_urdf(geometry, gimbal_is_root=root,
                                             gimbal_axis_sign=-1 if root else 1))
            children = [j.find('child').get('link') for j in robot.findall('joint')]
            assert len(children) == len(set(children)), 'URDF links must have a single parent'
            joint_map = {j.find('child').get('link'): j for j in robot.findall('joint')}
            frames = {'gimbal_yaw': np.eye(4)} if root else {'base_link': np.eye(4)}
            pending = list(robot.findall('joint'))
            while pending:
                ready = [j for j in pending if j.find('parent').get('link') in frames]
                assert ready, 'URDF frame tree must be connected'
                for joint in ready:
                    pending.remove(joint)
                    parent = joint.find('parent').get('link')
                    child = joint.find('child').get('link')
                    origin = joint.find('origin')
                    xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
                    rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
                    frames[child] = frames[parent] @ transform(xyz, rpy)
            bearing = transform(cad['joints']['gimbal_yaw']['xyz'],
                                (0, 0, positions['gimbal_yaw_joint']))
            cad_basis = transform(rpy=cad['joints']['gimbal_yaw']['rpy'])
            if root:
                assert np.allclose(frames['base_link'], np.linalg.inv(bearing), atol=2e-8)
                assert np.allclose(frames['gimbal_cad_frame'], cad_basis, atol=2e-8)
                for name in ('small_yaw', 'big_pitch', 'small_pitch'):
                    assert np.allclose(frames[name], np.linalg.inv(bearing) @ expected[name], atol=2e-8), name
                assert np.allclose(frames['front_mid360'], np.linalg.inv(bearing) @ expected['livox_frame'], atol=2e-8)
            else:
                assert np.allclose(frames['gimbal_yaw'], bearing, atol=2e-8)
                assert np.allclose(frames['gimbal_cad_frame'], expected['gimbal_yaw'], atol=2e-8)
                for name in ('small_yaw', 'big_pitch', 'small_pitch'):
                    assert np.allclose(frames[name], expected[name], atol=2e-8), name
                assert np.allclose(frames['front_mid360'], expected['livox_frame'], atol=2e-8)
            small = robot.find("joint[@name='small_yaw_joint']")
            big = robot.find("joint[@name='gimbal_yaw_joint']")
            assert small.get('type') == 'fixed'
            assert big.get('type') == ('fixed' if mode == 'passage' else 'continuous')
            pitch_kind = 'fixed' if mode == 'passage' else 'revolute'
            for name in ('big_pitch', 'small_pitch'):
                assert joint_map[name].get('type') == pitch_kind
        sdf = ET.fromstring(build_sdf(geometry, gimbal_spin_rate=1.5, gimbal_driver='external'))
        model = sdf.find('model')
        assert len(model.findall('link')) == len({x.get('name') for x in model.findall('link')})
        assert len(model.findall('joint')) == len({x.get('name') for x in model.findall('joint')})
        assert model.find("link[@name='front_mid360']/sensor[@name='front_mid360_lidar']") is not None
        assert float(geometry['collision']['envelope_radius']) >= math.hypot(*geometry['collision']['passage_size_xy']) / 2
        if mode == 'normal':
            # The runtime driver folds both pitch joints before yaw alignment.
            # Small yaw is locked mechanically in this model, unlike the preview.
            assert model.find("joint[@name='small_yaw_joint']").get('type') == 'fixed'
            assert not any(p.findtext('joint_name') == 'small_yaw_joint' for p in model.findall('plugin'))
            driver = model.find('plugin[command_in_gimbal_frame]')
            angles = np.fromstring(driver.findtext('passage_angles'), sep=' ')
            np.testing.assert_allclose(angles, [1.477, -1.443, -.153], atol=1.e-9)
            for joint in ('big_pitch_joint', 'small_pitch_joint', 'gimbal_yaw_joint'):
                assert model.find(f"joint[@name='{joint}']").get('type') == 'revolute'
            assert float(geometry['collision']['overall_height']) > 0.35
        if mode == 'passage':
            assert not any(p.find('gimbal_spin_rate') is not None and float(p.find('gimbal_spin_rate').text)
                           for p in model.findall('plugin'))
            assert positions == {
                'gimbal_yaw_joint': -0.153, 'small_yaw_joint': 0.0,
                'big_pitch_joint': 0.178, 'small_pitch_joint': -0.178,
            }
            # Check the preview mesh separately from the millimetre-rounded navigation bound.
            preview = forward_kinematics(expanded(), positions)
            cloud = np.concatenate([
                vertices(v['mesh']) @ preview[name][:3, :3].T + preview[name][:3, 3]
                for name, link in cad['links'].items() for v in link['visuals']
            ])
            top = cloud[:, 2].max()
            assert math.isclose(top, .245019, abs_tol=.00001)
            assert geometry['collision']['overall_height'] == math.ceil(top * 1000) / 1000 == .246
            assert math.isclose(geometry['collision']['passage_forward_yaw'], math.pi)
            # Rear edge first. Mirror both axes, then centre the entire lowered mesh.
            x, y = -cloud[:, :2].T
            offset = geometry['collision']['passage_lateral_offset']
            assert math.isclose(offset, .0430, abs_tol=.0001)
            assert math.isclose((y + offset).max(), -(y + offset).min(), abs_tol=1.e-7)
            size = geometry['collision']['passage_size_xy']
            np.testing.assert_allclose(size, [2 * abs(x).max(), np.ptp(y)], atol=1.e-7)
            np.testing.assert_allclose(size, [.73751, .68298], atol=.0001)


def test_real_dongshao_description_keeps_sensor_tree_connected():
    import xml.etree.ElementTree as ET
    from srm27_robot_description.dongshao_runtime import build_runtime_urdf
    from srm27_robot_description import load_geometry

    for mode in ('normal', 'passage'):
        geometry = load_geometry(model='dongshao', dongshao_mode=mode)
        robot = ET.fromstring(build_runtime_urdf(geometry, gimbal_is_root=True, real=True))
        kinds = {joint.get('name'): joint.get('type') for joint in robot.findall('joint')}
        assert kinds['livox_frame_joint'] == 'fixed'
        assert kinds['small_yaw_joint'] == 'fixed'
        assert kinds['big_pitch_joint'] == 'fixed'
        assert kinds['small_pitch_joint'] == 'fixed'
        assert kinds['gimbal_yaw_joint'] == ('fixed' if mode == 'passage' else 'continuous')


def test_dashboard_runtime_sensor_mounting_and_passage_velocity_frame():
    """Simulation uses CAD axes. The real MID-360 reports in its driver frame."""
    import math
    import sys
    import xml.etree.ElementTree as ET
    import numpy as np
    from srm27_robot_description import load_geometry
    from srm27_robot_description.model_builder import build_sdf, build_urdf
    from srm27_robot_description.dongshao_runtime import transform

    workspace = Path(__file__).resolve().parents[2]
    scripts = workspace / 'src/bringup/srm27_nav_tools/scripts'
    sys.path.insert(0, str(scripts))
    from srm_robot_description import build_description, lidar_mounting
    from simulation_ground_truth_odometry import load_lidar_extrinsic
    params = workspace / ('src/bringup/srm27_nav_bringup/config/real/'
                          'nav2_params_srm_minco_fakeyaw.yaml')
    for mode in ('normal', 'passage'):
        geometry = load_geometry(model='dongshao', dongshao_mode=mode)
        sim = ET.fromstring(build_urdf(geometry))
        sim_mount = lidar_mounting(sim, 'gimbal_yaw', 'front_mid360')
        fallback = load_lidar_extrinsic('dongshao', mode, 'gimbal_yaw')
        assert np.allclose(transform(sim_mount['xyz'], sim_mount['rpy']),
                           transform(fallback['xyz'], fallback['rpy']), atol=1e-9)
        # Rotate only the local sensor axes. A rotation around the chassis
        # origin would incorrectly change both the mounting point and tilt.
        cad_mount = transform(geometry['lidar']['xyz'], geometry['lidar']['rpy'])
        expected_real = cad_mount @ transform(rpy=(0., 0., -math.pi / 2))
        for inverted in (False, True):
            xml, mounting = build_description(str(params), '', '', robot_model='dongshao',
                dongshao_mode=mode, gimbal_is_root=inverted)
            real = ET.fromstring(xml)
            np.testing.assert_allclose(transform(mounting['xyz'], mounting['rpy']),
                                       expected_real, atol=1.e-8)
            assert real.find("joint[@name='small_yaw_joint']").get('type') == 'fixed'
            assert real.find("link[@name='livox_imu']") is not None
            assert real.find("link[@name='livox_scan']") is not None
            if mode == 'normal':
                assert real.find("joint[@name='gimbal_yaw_joint']/axis").get('xyz') == '0 0 1'
        sdf = ET.fromstring(build_sdf(geometry, command_in_gimbal_frame=True,
                                     gimbal_spin_rate=2.0, gimbal_driver='external'))
        plugin = next(p for p in sdf.findall('model/plugin')
                      if p.find('command_in_gimbal_frame') is not None)
        if mode == 'passage':
            angle = float(plugin.findtext('gimbal_fixed_yaw'))
            assert angle == geometry['dongshao']['positions']['gimbal_yaw_joint']
            assert plugin.find('gimbal_joint') is None
            assert np.allclose([math.cos(angle), math.sin(angle)],
                              transform(rpy=(0, 0, angle))[:2, 0])
        else:
            assert plugin.find('gimbal_fixed_yaw') is None
            assert plugin.find('gimbal_joint') is not None


def test_simulation_gimbal_rate_defaults_and_posture_lock():
    import math
    workspace = ROOT
    # Direct ROS launches must clamp the external gate as well as the SDF driver.
    path = workspace / 'src/bringup/srm27_nav_bringup/launch/nav_srm_simulation_launch.py'
    from launch import LaunchContext
    from launch.substitutions import PythonExpression, LaunchConfiguration
    # Use the launch's own expression, parsed from its source, without launching nodes.
    import ast
    tree = ast.parse(path.read_text())
    assignment = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                      and any(isinstance(t, ast.Name) and t.id == 'effective_gimbal_rate'
                              for t in n.targets))
    expression = eval(compile(ast.Expression(assignment.value), str(path), 'eval'),
        {'PythonExpression': PythonExpression, 'LaunchConfiguration': LaunchConfiguration,
         'use_zlocalization_backend': LaunchConfiguration('backend'),
         'effective_yaw_mode': LaunchConfiguration('yaw'),
         'gimbal_rate_arg': LaunchConfiguration('rate')})
    context = LaunchContext()
    for mode, rate, expected in [('passage', 'auto', 0), ('passage', '2.0', 0),
                                 ('normal', 'auto', -math.radians(150)), ('normal', '1.5', 1.5), ('normal', '0', 0)]:
        context.launch_configurations.update(robot_model='dongshao', dongshao_mode=mode,
                                             backend='False', yaw='spin', rate=rate)
        assert math.isclose(float(expression.perform(context)), expected)
    for model in ('cos', 'legacy'):
        context.launch_configurations.update(robot_model=model, dongshao_mode='normal', rate='auto')
        assert float(expression.perform(context)) == -1.


def test_runtime_yaw_feedback_sign_and_lidar_following():
    import xml.etree.ElementTree as ET
    import numpy as np
    from srm27_robot_description import load_geometry
    from srm27_robot_description.dongshao_runtime import (
        build_runtime_urdf, cad_transforms, joint_transform, transform)

    geometry = load_geometry(model='dongshao', dongshao_mode='normal')
    cad = geometry['dongshao']['cad']
    positions = dict(geometry['dongshao']['positions'])
    positions['gimbal_yaw_joint'] = 0.61
    expected = cad_transforms(cad, positions)
    # Gazebo publishes upper-to-chassis yaw. Real protocol publishes its inverse
    # for the inverted tree, so both must reconstruct the same physical pose.
    for inverted, real, sign, feedback in [(False, False, 1, 0.61),
                                           (True, False, -1, 0.61),
                                           (True, True, 1, -0.61)]:
        robot = ET.fromstring(build_runtime_urdf(geometry, inverted, sign, real=real,
            lidar_link_name="livox_frame" if real else None))
        frames = {'gimbal_yaw' if inverted else 'base_link': np.eye(4)}
        pending = list(robot.findall('joint'))
        while pending:
            ready = [j for j in pending if j.find('parent').get('link') in frames]
            assert ready
            for joint in ready:
                origin = joint.find('origin')
                xyz = list(map(float, origin.get('xyz', '0 0 0').split())) if origin is not None else [0]*3
                rpy = list(map(float, origin.get('rpy', '0 0 0').split())) if origin is not None else [0]*3
                axis = joint.find('axis')
                axis = list(map(float, axis.get('xyz').split())) if axis is not None else [0,0,1]
                angle = feedback if joint.get('name') == 'gimbal_yaw_joint' else 0
                frames[joint.find('child').get('link')] = (
                    frames[joint.find('parent').get('link')] @
                    joint_transform(dict(xyz=xyz,rpy=rpy,axis=axis), angle))
                pending.remove(joint)
        lidar = 'livox_frame' if real else 'front_mid360'
        actual = np.linalg.inv(frames['base_link']) @ frames[lidar]
        assert np.allclose(actual, expected['livox_frame'], atol=1e-8)
