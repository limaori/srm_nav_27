#!/usr/bin/env python3
"""Export the dongshao STEP assembly into articulated link meshes and geometry.

Run serially with OMP_NUM_THREADS=1 and OPENBLAS_NUM_THREADS=1. The optional
cache holds source BREP shapes, assembly placements and a source SHA-256 stamp.
It is never needed to view the exported robot.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from OCP.BRep import BRep_Builder
from OCP.BRepTools import BRepTools
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from export_sentry_meshes import tessellate, stl_data, chassis_collision_mesh

ROOT = Path(__file__).resolve().parents[2]
DESCRIPTION = ROOT / 'src/simulation/srm27_robot_description'
# Same chassis convention as COS, independent of the gimbal CAD pose.
CAD_TO_ROS = np.array([[0., 0., -1.], [1., 0., 0.], [0., -1., 0.]])
COLORS = {
    'carbon': [0.16, 0.19, 0.22, 1.0], 'metal': [0.70, 0.73, 0.76, 1.0],
    'plastic': [0.42, 0.46, 0.50, 1.0], 'rubber': [0.10, 0.11, 0.12, 1.0],
    'armor': [0.64, 0.18, 0.15, 1.0], 'sensor': [0.30, 0.48, 0.65, 1.0],
}


def source_hash(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(data)
    return result.hexdigest()


def cache_assembly(step, cache, digest):
    """Retain placements and unique BREP definitions without loading electronics meshes."""
    stamp = cache / 'source.sha256'
    if stamp.exists() and stamp.read_text().strip() == digest and (cache / 'assembly.json').exists():
        return json.loads((cache / 'assembly.json').read_text())
    cache.mkdir(parents=True, exist_ok=True)
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(False)
    reader.SetLayerMode(False)
    reader.SetPropsMode(False)
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    if reader.ReadFile(str(step)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f'Cannot load STEP {step}')
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    if roots.Length() != 1:
        raise ValueError('Expected one assembly root')
    records, written = [], set()

    def visit(label, path, parent):
        ref = TDF_Label()
        is_ref = tool.GetReferredShape_s(label, ref)
        definition = ref if is_ref else label
        location = parent.Multiplied(tool.GetLocation_s(label)) if is_ref else parent
        transform = location.Transformation()
        attr = TDataStd_Name()
        name = attr.Get().ToExtString() if definition.FindAttribute(TDataStd_Name.GetID_s(), attr) else ''
        children = TDF_LabelSequence()
        tool.GetComponents_s(definition, children)
        record = dict(path=list(path), name=name, children=children.Length(), transform=[
            [transform.Value(i, j) for j in range(1, 5)] for i in range(1, 4)])
        records.append(record)
        if children.Length() == 0:
            key = f'{definition.Tag()}.brep'
            record['brep'] = key
            if key not in written:
                BRepTools.Write_s(tool.GetShape_s(definition), str(cache / key))
                written.add(key)
        for i in range(1, children.Length() + 1):
            child = children.Value(i)
            visit(child, (*path, child.Tag()), location)

    from OCP.TopLoc import TopLoc_Location
    visit(roots.Value(1), (), TopLoc_Location())
    (cache / 'assembly.json').write_text(json.dumps(records, ensure_ascii=False, indent=2))
    stamp.write_text(digest + '\n')
    return records


def selected_groups(records):
    """Instance indices refer to this STEP revision, with name guards below."""
    leaves = {tuple(r['path']): r for r in records if 'brep' in r}
    groups = {}

    def add(name, prefixes):
        paths = [p for p in leaves if any(p[:len(pre)] == tuple(pre) for pre in prefixes)]
        used = {p for values in groups.values() for p in values}
        if used.intersection(paths):
            raise ValueError(f'Duplicate part assignment for {name}')
        groups[name] = paths

    wheel_ids = [39, 46, 47, 48]
    wheel_prefixes = [(1, i, 1) for i in wheel_ids]
    chassis_words = ('铝方管', '碳纤', '碳板', '轮组保护', '导轮', 'PLA-防撞',
                     '装甲板(自建模)', '电池+电池架', '摇臂', '导轨固定', '电机座',
                     '滑块固定', 'MGN9', 'KJ110', '配件-电机3508', '联轴器')
    chassis = [p for p, r in leaves.items() if p[0] == 1
               and not any(p[:3] == pre for pre in wheel_prefixes)
               and p[:2] not in [(1, i) for i in (24, 181, 183, 184, 185)]
               and any(word in r['name'] for word in chassis_words)]
    chassis += [(1, i) for i in (21, 22, 23, 25, 27, 37, 38)]
    add('base_link', sorted(set(chassis)))
    add('gimbal_yaw', [(1, i) for i in (24, 181, 183, 184, 185)] + [(2, i) for i in (
        1, 3, 4, 5, 13, 14, 16, 23, 24, 26, 27, 28, 44, 45, 47, 49, 50,
        *range(51, 85), 86, 87, 88, 89, 90, 92, 93, 94, 95, 96, 97, 98, 99,
        100, 101, 102, 103, 104, 110, 111, 112, 126, 128)])
    add('small_yaw', [(2, i) for i in (6, 7, 10, 15, 17, 18, 19, 20, 21, 22, 31, 43, 127)])
    add('big_pitch', [(2, i) for i in (8, 12, 39, 40, 41, 42, 115, 116, 118, 122, 129)])
    # The C-board mounting plate contacts the terminal connecting plate (2,120).
    # It moves with the head through both pitch axes.
    add('small_pitch', [(2, i) for i in (113, 117, 119, 120, 121, 123, 124, 125)] +
        [(2, 48, i) for i in (1, 2, 3, 4, 5, 6, 7, 8, 12, 18, 20, 21, 22, 23, 27, 28, 33)])
    add('livox_frame', [(2, 46)])
    add('camera_link', [(2, 48, 19)])
    add('camera_aux_left_link', [(2, 85)])
    add('camera_aux_right_link', [(2, 91)])
    for name, i in zip(('front_left', 'rear_left', 'rear_right', 'front_right'), wheel_ids):
        # Keep discs, spacers and roller bodies, discard individual bolts/nuts/pins.
        pre = (1, i, 1)
        paths = [p for p, r in leaves.items() if p[:3] == pre
                 and any(w in r['name'] for w in ('全向轮中间夹板', '全向轮外板',
                     '全向轮内板', '全向轮内中间垫块', '白色滚子'))]
        add('wheel_' + name, paths)
    guards = {(1, 23): '大yaw轴承', (2, 5): '小yaw轴承', (2, 7): '大pitch',
              (2, 116): '小pitch', (2, 113): 'c板安装', (2, 46, 1): 'MID-360', (2, 48, 19): '工业相机'}
    for path, word in guards.items():
        if path not in leaves or word not in leaves[path]['name']:
            raise ValueError(f'STEP revision differs at {path}, expected {word}')
    for name, paths in groups.items():
        if not paths:
            raise ValueError(f'No parts selected for {name}')
    return groups, leaves


def matrix(record):
    value = np.eye(4)
    value[:3, :] = record['transform']
    return value


def pose(origin, rotation=None):
    value = np.eye(4)
    value[:3, 3] = origin
    if rotation is not None:
        value[:3, :3] = rotation
    return value


def numbers(values):
    return np.round(values, 9).tolist()


def use_component_envelope(name):
    # Purchased modules contain internal solids and contact surfaces. Their
    # convex exterior retains installation size without the internal tessellation.
    return any(word in name for word in (
        'DM-J4310', '配件-电机3508', 'M2006电机屁股', 'TB47D电池',
        'RoboMaster 灯条', '测速模块', 'RoboMaster相机图传'))


def material(name, link):
    if link.startswith('camera') or link == 'livox_frame':
        return 'sensor'
    if '白色滚子' in name:
        return 'rubber'
    if '装甲板(自建模)' in name:
        return 'armor'
    if '碳' in name:
        return 'carbon'
    if any(word in name for word in ('PLA', '打印', '保护', '亚克力', '电池')):
        return 'plastic'
    return 'metal'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    parser.add_argument('--cache', type=Path, default=ROOT / '.cache/dongshao_cad')
    parser.add_argument('--output', type=Path, default=DESCRIPTION / 'meshes/sentry/dong')
    args = parser.parse_args()
    digest = source_hash(args.step)
    records = cache_assembly(args.step, args.cache, digest)
    by_path = {tuple(r['path']): r for r in records}
    groups, leaves = selected_groups(records)
    # Cache triangulation in definition coordinates, tessellate serially.
    definitions, triangles = {}, {}
    for link, paths in groups.items():
        print('Tessellating', link, len(paths), 'parts', flush=True)
        for path in paths:
            record = leaves[path]
            key = record['brep']
            if key not in definitions:
                shape = TopoDS_Shape()
                BRepTools.Read_s(shape, str(args.cache / key), BRep_Builder())
                definitions[key] = tessellate(shape, 0.45)
            transform = matrix(record)
            triangles[path] = definitions[key] @ transform[:3, :3].T + transform[:3, 3]
    wheel_paths = [p for name, paths in groups.items() if name.startswith('wheel_') for p in paths]
    ground_cad_y = max(float(triangles[p][:, :, 1].max()) for p in wheel_paths)
    shift = np.array([0., 0., ground_cad_y / 1000.])

    def base_point(p):
        return CAD_TO_ROS @ np.asarray(p) / 1000. + shift

    big_yaw_cad = matrix(by_path[(1, 23)])[:3, 3]
    big_yaw_cad[1] = -73.005  # bearing midplane, bounds -77.005 .. -69.005 mm
    small_yaw_cad = matrix(by_path[(2, 5)])[:3, 3]
    # Both pitch axes are parallel. The bearing local +Y is the cylinder axis.
    axis_cad = -matrix(by_path[(2, 7)])[:3, 1]
    forward_cad = np.cross(axis_cad, [0., -1., 0.])
    yaw_rotation = np.column_stack((CAD_TO_ROS @ forward_cad,
                                   CAD_TO_ROS @ axis_cad, [0., 0., 1.]))
    pitch_centres = []
    for path in ((2, 7), (2, 116)):
        p = matrix(by_path[path])[:3, 3]
        p -= axis_cad * np.dot(p - small_yaw_cad, axis_cad)
        pitch_centres.append(p)
    frames = {'base_link': np.eye(4), 'gimbal_yaw': pose(base_point(big_yaw_cad), yaw_rotation),
              'small_yaw': pose(base_point(small_yaw_cad), yaw_rotation),
              'big_pitch': pose(base_point(pitch_centres[0]), yaw_rotation),
              'small_pitch': pose(base_point(pitch_centres[1]), yaw_rotation)}
    # Camera part -X is lens forward, +Y is image down. Expose body axes x/y/z
    # and a separate optical frame. Positions remain CAD mounting references.
    camera_basis = np.array([[-1., 0., 0.], [0., 0., -1.], [0., -1., 0.]])
    lidar_basis = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
    sensors = {'livox_frame': ((2, 46, 1), lidar_basis),
               'camera_link': ((2, 48, 19), camera_basis),
               'camera_aux_left_link': ((2, 85), camera_basis),
               'camera_aux_right_link': ((2, 91), camera_basis)}
    for link, (path, basis) in sensors.items():
        tr = matrix(by_path[path])
        frames[link] = pose(base_point(tr[:3, 3]), CAD_TO_ROS @ tr[:3, :3] @ basis)
    for name, i in zip(('front_left', 'rear_left', 'rear_right', 'front_right'), (39, 46, 47, 48)):
        tr = matrix(by_path[(1, i, 1)])
        frames['wheel_' + name] = pose(base_point(tr[:3, 3]))

    parents = {'gimbal_yaw': 'base_link', 'small_yaw': 'gimbal_yaw',
               'big_pitch': 'small_yaw', 'small_pitch': 'big_pitch',
               'livox_frame': 'gimbal_yaw', 'camera_link': 'small_pitch',
               'camera_aux_left_link': 'gimbal_yaw', 'camera_aux_right_link': 'gimbal_yaw'}
    parents.update({name: 'base_link' for name in groups if name.startswith('wheel_')})
    geometry = dict(robot={'name': 'srm27_sentry_dong', 'base_link': 'base_link'},
        coordinate_convention={'cad_to_ros': CAD_TO_ROS.tolist(),
            'ground_shift_m': numbers(shift), 'units': 'm, rad, kg',
            'joint_zero': 'STEP assembled pose; encoder offsets uncalibrated'}, links={}, joints={})
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = dict(source_file=args.step.name, source_sha256=digest,
        coordinates=geometry['coordinate_convention'], meshes={}, omitted='fasteners, electronics internals, roller pins',
        assumptions=['Joint chain inferred from bearing axes and mounting parts',
                     'CAD mounting references are not calibrated optical or LiDAR/IMU centres',
                     'Preview joint bounds and mass estimates are not hardware limits'])
    masses = {'base_link': 8.7, 'gimbal_yaw': 2., 'small_yaw': .4,
              'big_pitch': .5, 'small_pitch': .8, 'livox_frame': .25}
    budget = {'base_link': 36000, 'gimbal_yaw': 22000, 'small_yaw': 10000,
              'big_pitch': 14000, 'small_pitch': 18000}
    for link, paths in groups.items():
        transform = frames[link]
        buckets = {}
        raw_count = sum(len(triangles[p]) for p in paths
                        if not use_component_envelope(leaves[p]['name']))
        for path in paths:
            base = triangles[path] @ CAD_TO_ROS.T / 1000. + shift
            local = (base - transform[:3, 3]) @ transform[:3, :3]
            key = material(leaves[path]['name'], link)
            if use_component_envelope(leaves[path]['name']):
                local = chassis_collision_mesh(local)
            # Separate STEP parts can share coincident interfaces. Simplifying
            # their welded union merges those interfaces and damages surfaces.
            # Keep each part independent and work in mm during QEM.
            part_name = link + '_' + '_'.join(map(str, path))
            target = max(240, int(budget.get(link, 6000) * len(local) / max(raw_count, 1)))
            _, local = stl_data(part_name, local, simplification_scale=1000.0,
                                triangle_budget=target)
            buckets.setdefault(key, []).append(local)
        visuals, all_meshes = [], []
        for key, blocks in buckets.items():
            data = np.concatenate(blocks)
            # Combine already reduced parts without welding their interfaces.
            filename = f'{link}_{key}'
            blob, mesh = stl_data(filename, data, triangle_budget=len(data))
            (args.output / (filename + '.stl')).write_bytes(blob)
            all_meshes.append(mesh)
            visuals.append(dict(mesh=f'sentry/dong/{filename}.stl', rgba=COLORS[key]))
            manifest['meshes'][filename + '.stl'] = dict(triangles=len(mesh), bytes=len(blob),
                bounds_m=numbers(np.array([mesh.min((0, 1)), mesh.max((0, 1))])))
        mesh = np.concatenate(all_meshes)
        collision = chassis_collision_mesh(mesh)
        blob, collision = stl_data(link + '_collision', collision)
        (args.output / (link + '_collision.stl')).write_bytes(blob)
        bounds = np.array([mesh.min((0, 1)), mesh.max((0, 1))])
        geometry['links'][link] = dict(visuals=visuals, collision_mesh=f'sentry/dong/{link}_collision.stl',
            bounds=numbers(bounds), mass_estimate_kg=masses.get(link, .26 if link.startswith('wheel_') else .10))
        manifest['meshes'][link + '_collision.stl'] = dict(triangles=len(collision), bytes=len(blob),
            bounds_m=numbers(bounds))
        manifest.setdefault('parts', {})[link] = [dict(
            path=list(p), name=leaves[p]['name'], raw_triangles=len(triangles[p]),
            representation=('convex_component_envelope'
                if use_component_envelope(leaves[p]['name']) else 'CAD_surface'),
        ) for p in paths]
        manifest.setdefault('assembled_link_poses', {})[link] = numbers(transform)
        if link == 'base_link':
            continue
        relative = np.linalg.inv(frames[parents[link]]) @ frames[link]
        joint = dict(parent=parents[link], child=link, xyz=numbers(relative[:3, 3]),
            rpy=numbers(Rotation.from_matrix(relative[:3, :3]).as_euler('xyz')), type='fixed')
        if link in ('gimbal_yaw', 'small_yaw', 'big_pitch', 'small_pitch'):
            joint.update(type='continuous' if link == 'gimbal_yaw' else 'revolute',
                axis=[0., 0., 1.] if 'yaw' in link else [0., 1., 0.],
                preview_lower=-math.pi if 'yaw' in link else -math.pi / 2,
                preview_upper=math.pi if 'yaw' in link else math.pi / 2,
                effort_estimate=1., velocity_estimate=1.)
        if link.startswith('wheel_'):
            i = {'wheel_front_left': 39, 'wheel_rear_left': 46,
                 'wheel_rear_right': 47, 'wheel_front_right': 48}[link]
            axis = CAD_TO_ROS @ matrix(by_path[(1, i, 1)])[:3, 1]
            joint.update(type='continuous', axis=numbers(axis), effort_estimate=1., velocity_estimate=1.)
        geometry['joints'][link] = joint
    geometry_path = DESCRIPTION / 'config/srm27_sentry_dong_geometry.yaml'
    geometry_path.write_text('# STEP-derived geometry. Masses and joint bounds are preview estimates.\n'
        '# Two pitch joints and small yaw remain independently movable.\n'
        + yaml.safe_dump(geometry, sort_keys=False, allow_unicode=True))
    (args.output / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    import xacro
    urdf = xacro.process_file(
        str(DESCRIPTION / 'urdf/srm27_sentry_dong.urdf.xacro'),
        mappings={'geometry_file': str(geometry_path)},
    ).toprettyxml(indent='  ')
    (DESCRIPTION / 'urdf/srm27_sentry_dong.urdf').write_text(urdf)
    print('Wrote', geometry_path, flush=True)
    print('Ground shift', shift, 'CAD to ROS determinant', np.linalg.det(CAD_TO_ROS), flush=True)


if __name__ == '__main__':
    main()
