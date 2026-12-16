#!/usr/bin/env python3
"""Plan/copy dependency sources into a NEW workspace; never build or launch ROS."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET

try:
    from catkin_pkg.condition import evaluate_condition
    import yaml
except ImportError as error:
    raise SystemExit('Preparation needs catkin_pkg and yaml in Docker /usr/bin/python3; '
                     'no workspace created. Missing module: ' + str(error))

BASE = Path('/opt/ros/humble')
CORE = {'racecar_bringup', 'racecar_control', 'racecar_sensors',
        'vesc_msgs', 'vesc_driver', 'vesc_ackermann'}
ROOTS = CORE | {'sllidar_ros2', 'robot_localization', 'slam_toolbox',
                'nav2_bringup', 'nav2_smac_planner',
                'nav2_regulated_pure_pursuit_controller', 'nav2_map_server',
                'zed_wrapper', 'zed_components'}
DEPEND_TAGS = {'depend', 'build_depend', 'buildtool_depend',
               'build_export_depend', 'buildtool_export_depend', 'exec_depend'}
SKIP = {'.git', '.svn', '__pycache__', '.pytest_cache', 'build', 'install', 'log'}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def within(path, parent):
    return path == parent or parent in path.parents


def package_name(path):
    name = ET.parse(path).getroot().findtext('name', '').strip()
    if not re.fullmatch(r'[a-zA-Z][a-zA-Z0-9_]*', name):
        raise ValueError('Invalid ROS package name in ' + str(path))
    return name


def scan_packages(root):
    result = {}
    for directory, directories, files in os.walk(root, followlinks=False):
        directories[:] = sorted(d for d in directories if d not in SKIP
                                and not (Path(directory) / d).is_symlink())
        if any(marker in files for marker in ('COLCON_IGNORE', 'AMENT_IGNORE', 'CATKIN_IGNORE')):
            directories[:] = []
            continue
        if 'package.xml' not in files:
            continue
        path = Path(directory)
        name = package_name(path / 'package.xml')
        if name in result:
            raise ValueError('Duplicate source package ' + name)
        result[name] = path
        # A package may contain third-party package.xml files that are not ROS targets.
        directories[:] = []
    return result


def dependencies(path, memberships):
    context = dict(os.environ, ROS_VERSION='2', ROS_DISTRO='humble', ROS_PYTHON_VERSION='3')
    result = set()
    for item in ET.parse(path / 'package.xml').getroot():
        if not evaluate_condition(item.get('condition'), context):
            continue
        if item.tag in DEPEND_TAGS and item.text:
            result.add(item.text.strip())
        elif item.tag == 'group_depend' and item.text:
            result.update(memberships.get(item.text.strip(), set()))
    return result


def verify_payload(payload):
    manifest = json.loads((payload / 'MANIFEST.json').read_text())
    listed = {item['path'] for item in manifest['files']}
    actual = {str(p.relative_to(payload)) for p in payload.rglob('*')
              if p.is_file() and p.name != 'MANIFEST.json'
              and '__pycache__' not in p.parts and '.pytest_cache' not in p.parts
              and p.suffix != '.pyc'}
    if actual != listed:
        raise ValueError('Extracted package inventory differs from MANIFEST.json')
    for item in manifest['files']:
        relative = Path(item['path'])
        if relative.is_absolute() or '..' in relative.parts:
            raise ValueError('Unsafe payload path')
        path = payload / relative
        if path.is_symlink() or digest(path) != item['sha256']:
            raise ValueError('Payload hash mismatch: ' + str(relative))


def safe_copytree(source, target, allowed_root):
    for directory, directories, files in os.walk(source, followlinks=False):
        directories[:] = [d for d in directories if d not in SKIP]
        for name in directories + files:
            path = Path(directory) / name
            if path.is_symlink():
                if not within(path.resolve(), allowed_root) or not path.resolve().is_file():
                    raise ValueError('External/directory symlink in source: ' + str(path))
            elif not path.is_dir() and not path.is_file():
                raise ValueError('Non-regular source file: ' + str(path))
    shutil.copytree(source, target, ignore=shutil.ignore_patterns(
        *SKIP, '*.pyc', '*.egg-info'))


def source_root(path, donor):
    # Preserve ZED repository-relative common assets and sibling package paths.
    relative = path.relative_to(donor / 'src')
    if relative.parts[0].lower().startswith('zed'):
        return donor / 'src' / relative.parts[0]
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--donor', default='/home/jetson/ros2_ws')
    parser.add_argument('--profile-workspace', required=True)
    parser.add_argument('--workspace', default='/home/jetson/racecar_ws')
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    payload = Path(__file__).resolve().parents[1]
    donor, profile_workspace, workspace = (
        Path(value).expanduser().resolve()
        for value in (args.donor, args.profile_workspace, args.workspace))
    for other in (payload, donor, profile_workspace, BASE):
        if within(workspace, other) or within(other, workspace):
            raise ValueError('New workspace must be separate from existing paths')
    if workspace.exists():
        raise ValueError('Target already exists; nothing overwritten: ' + str(workspace))
    if not (BASE / 'setup.bash').is_file():
        raise ValueError('ROS 2 Humble system installation is missing')
    verify_payload(payload)
    profile = profile_workspace / 'src/racecar_bringup/config/vehicle.yaml'
    vehicle = yaml.safe_load(profile.read_text())
    if not all(key in vehicle for key in ('geometry', 'vesc', 'imu', 'lidar', 'zed')):
        raise ValueError('Existing calibrated vehicle profile is incomplete')
    sources = scan_packages(donor / 'src')
    core_sources = scan_packages(payload / 'src')
    if set(core_sources) != CORE:
        raise ValueError('Prepared core package set is unexpected')
    system_index = BASE / 'share/ament_index/resource_index/packages'
    system = {p.name for p in system_index.iterdir() if p.is_file()}
    donor_index = donor / 'install'
    memberships = {}
    for name, path in dict(sources, **core_sources).items():
        for item in ET.parse(path / 'package.xml').getroot().findall('member_of_group'):
            if item.text:
                memberships.setdefault(item.text.strip(), set()).add(name)
    local = dict(core_sources)
    selected_system, system_or_missing = set(), set()
    optional_camera = {'zed_interfaces', 'zed_description'} & (set(sources) | system)
    queue = sorted(ROOTS | optional_camera)
    visited = set()
    while queue:
        name = queue.pop(0)
        if name in visited:
            continue
        visited.add(name)
        if name in core_sources:
            path = core_sources[name]
        elif name in sources and (name == 'sllidar_ros2' or name.startswith('zed_')
                                  or name not in system):
            path = sources[name]
            local[name] = path
        elif name in system:
            selected_system.add(name)
            continue
        elif name in sources:
            path = sources[name]
            local[name] = path
        else:
            installed_only = (donor_index / name / 'share/ament_index/resource_index/packages' / name).exists()
            installed_only |= (donor_index / 'share/ament_index/resource_index/packages' / name).exists()
            if name in ROOTS or installed_only:
                raise ValueError('Package has no usable source or /opt/ros/humble copy: ' + name)
            # XML dependencies also name OS libraries, e.g. eigen and libboost-dev.
            # Keep these visible; the compiler/rosdep must resolve them, never the old ROS overlay.
            system_or_missing.add(name)
            continue
        queue.extend(sorted(dependencies(path, memberships) - visited))
    roots = []
    for name, path in sorted(local.items()):
        if name in CORE:
            continue
        root = source_root(path, donor)
        if not any(within(root, existing) for existing in roots):
            roots = [existing for existing in roots if not within(existing, root)] + [root]
    report = {
        'format': 1, 'workspace': str(workspace), 'system_ros': str(BASE),
        'donor_sources_read_only': str(donor),
        'calibrated_profile_source': str(profile), 'calibrated_profile_sha256': digest(profile),
        'local_packages': sorted(local), 'system_packages': sorted(selected_system),
        'system_libraries_or_unresolved_dependencies': sorted(system_or_missing),
        'source_packages': {name: str(path) for name, path in sorted(local.items())},
        'local_source_paths': {name: str(Path('src') / name) if name in CORE else
                               str(Path('src/vendor') / path.relative_to(donor / 'src'))
                               for name, path in sorted(local.items())},
        'source_imports': [str(path) for path in sorted(roots)],
        'old_workspace_runtime_fallback_allowed': False,
        'built': False, 'hardware_verified': False,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not args.apply:
        print('PLAN ONLY: no workspace created. Add --apply to copy sources; no build or launch.')
        return
    if not workspace.parent.is_dir():
        raise ValueError('Target parent directory must already exist')
    temporary = Path(tempfile.mkdtemp(prefix='.racecar_clean_prepare_', dir=workspace.parent))
    try:
        for folder in ('src', 'tools', 'docs', 'tests', 'benchmarks'):
            safe_copytree(payload / folder, temporary / folder, payload)
        for filename in ('LICENSE', 'NOTICE.txt', 'VERSION', 'README.md', 'MANIFEST.json'):
            shutil.copy2(payload / filename, temporary / filename)
        for root in sorted(roots):
            target = temporary / 'src/vendor' / root.relative_to(donor / 'src')
            target.parent.mkdir(parents=True, exist_ok=True)
            safe_copytree(root, target, donor / 'src')
        copied_profile = temporary / 'src/racecar_bringup/config/vehicle.yaml'
        shutil.copy2(profile, copied_profile)
        if digest(copied_profile) != report['calibrated_profile_sha256']:
            raise ValueError('Vehicle profile changed during preparation; not installed')
        sdk = temporary / report['local_source_paths'].get('sllidar_ros2', 'missing') / 'sdk/src/sl_async_transceiver.cpp'
        sdk_patch = json.loads((payload / 'tools/lidar_sdk_known_fix.json').read_text())
        report['lidar_sdk_fix'] = {'applied': False, 'reason': 'SDK source differs; copied unchanged'}
        if sdk.is_file() and digest(sdk) == sdk_patch['before_sha256']:
            text = sdk.read_text()
            if text.count(sdk_patch['before']) != 1:
                raise ValueError('Known SDK patch context mismatch')
            sdk.write_text(text.replace(sdk_patch['before'], sdk_patch['after'], 1))
            report['lidar_sdk_fix'] = {'applied': True, 'before_sha256': sdk_patch['before_sha256'],
                                       'after_sha256': digest(sdk), 'scope': 'new workspace copy only'}
        (temporary / 'UNDERLAY.path').write_text(str(BASE) + '\n')
        for folder in ('maps', 'runs', 'bags'):
            (temporary / 'data' / folder).mkdir(parents=True)
        (temporary / 'STANDALONE.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        os.rename(temporary, workspace)
    except Exception:
        shutil.rmtree(temporary)
        raise
    print('Prepared:', workspace)
    print('LiDAR SDK copy:', json.dumps(report['lidar_sdk_fix']))
    print('Old workspaces unchanged. No build, launch, serial port or motor operation performed.')
    print('Next: bash ' + str(workspace / 'tools/build_tx2.sh'))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, ET.ParseError) as error:
        raise SystemExit('ERROR: ' + str(error))
