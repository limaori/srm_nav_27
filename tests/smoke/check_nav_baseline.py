#!/usr/bin/env python3
"""Read-only SRM27 install preflight; no nodes, launch actions or package fallbacks."""
import importlib
import json
from pathlib import Path
from runpy import run_path

from ament_index_python.packages import get_package_prefix

ROOT = Path(__file__).resolve().parents[2]
INSTALL = ROOT / 'install'


def check_install():
    errors = []
    report = {'prefixes': {}, 'profiles': {}, 'launch': [], 'messages': [], 'errors': errors}

    def check(label, action):
        try:
            action()
        except Exception as exc:
            errors.append(f'{label}: {type(exc).__name__}: {str(exc).split(", searching:")[0][:200]}')

    def share(name):
        prefix = Path(get_package_prefix(name)).resolve()
        report['prefixes'][name] = str(prefix)
        if prefix not in (INSTALL.resolve(), (INSTALL / name).resolve()):
            raise ValueError(f'unexpected prefix {prefix}')
        return prefix / 'share' / name

    def message(name):
        package = 'srm27_minco_interfaces'
        prefix = share(package).parent.parent
        module = importlib.import_module(package + '.msg')
        if not Path(module.__file__).absolute().is_relative_to(prefix):
            raise ValueError(module.__file__)
        cls = getattr(module, name)
        type(cls).__import_type_support__()
        if type(cls)._TYPE_SUPPORT is None:
            raise ValueError('no type support')
        if name in ('MincoPathRequest', 'MincoTrajectory'):
            from rclpy.serialization import deserialize_message, serialize_message
            msg = cls(goal_epoch=7, path_version=(1 << 52) + 123)
            decoded = deserialize_message(serialize_message(msg), cls)
            if (decoded.goal_epoch, decoded.path_version) != (msg.goal_epoch, msg.path_version):
                raise ValueError('request identity lost on wire')
        report['messages'].append(name)

    def launch(mode):
        path = share('srm27_nav_bringup') / 'launch' / f'nav_srm_{mode}_launch.py'
        run_path(str(path))['generate_launch_description']
        report['launch'].append(str(path))

    def profile(origin, mode):
        name = 'srm27_zlocalization_backend'
        base = ROOT / 'src/localization/backend' / name if origin == 'src' else share(name)
        load = run_path(str(base / 'launch/backend.launch.py'))['load_params']
        cfg = load(base / 'config' / f'srm27_localization_{mode}.yaml')['recovery']
        values = [cfg['suspect_search_radius'], cfg['lost_search_radius'],
                  cfg['automatic_when_lost'], cfg['source']['max_rotation_deg'],
                  cfg['max_translation_correction'], cfg['max_rotation_correction_deg']]
        report['profiles'][f'{origin}/{mode}'] = values
        if values != [5, 12, False, 20, 2.5, 20] or values[2] is not False:
            raise ValueError(values)

    expected = sorted(p.stem for p in (ROOT / 'src/interfaces/srm27_minco_interfaces/msg').glob('*.msg'))
    if len(expected) != 6:
        errors.append(f'expected six source messages, got {expected}')
    for name in expected:
        check(name, lambda: message(name))
    check('srm27_passage', lambda: share('srm27_passage'))
    for mode in ('real', 'simulation'):
        check(mode, lambda: launch(mode))
    for origin in ('src', 'install'):
        for mode in ('real', 'sim'):
            check(f'{origin}/{mode}', lambda: profile(origin, mode))
    return report


if __name__ == '__main__':
    result = check_install()
    print(json.dumps(result, indent=2))
    raise SystemExit(int(bool(result['errors'])))
