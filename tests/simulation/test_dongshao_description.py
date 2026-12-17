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

    def test_zero_pose_matches_step_assembly(self):
        poses = forward_kinematics(self.robot)
        for link, transform in self.manifest['assembled_link_poses'].items():
            np.testing.assert_allclose(poses[link], transform, atol=3e-9, err_msg=link)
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
        for mode, expected in [('normal', [-1.299, 1.265]), ('passage', [.212, -.110])]:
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
        self.assertEqual(parameters['dependent_joints.gimbal_yaw_joint.offset'], .527)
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
        for lower, upper in [('', '1'), ('nan', '1'), ('0.8', '0.2'), ('-4', '4'), ('-1', '0')]:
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
