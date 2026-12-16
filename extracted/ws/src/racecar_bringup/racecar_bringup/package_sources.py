"""Reject old ROS overlays before constructing any vehicle process."""
import json
import os
from pathlib import Path

from ament_index_python.packages import (
    PackageNotFoundError, get_package_prefix, get_packages_with_prefixes)


def inside(path, root):
    return path == root or root in path.parents


def verify_workspace(workspace, verbose=False):
    workspace = Path(workspace).resolve()
    plan = json.loads((workspace / 'STANDALONE.json').read_text())
    installation = workspace / 'install'
    system = Path('/opt/ros/humble').resolve()
    failures = []
    # Check the full visible package index as well as required packages: old
    # plugin/interface dependencies must not leak through another sourced shell.
    for name, prefix in get_packages_with_prefixes().items():
        resolved = Path(prefix).resolve()
        if not inside(resolved, installation) and not inside(resolved, system):
            failures.append(name + ' -> ' + str(resolved))
    for name in plan['local_packages'] + plan['system_packages']:
        try:
            prefix = Path(get_package_prefix(name)).resolve()
        except PackageNotFoundError:
            failures.append('Missing package: ' + name)
            continue
        expected = installation if name in plan['local_packages'] else system
        if not inside(prefix, expected):
            failures.append('Wrong source for ' + name + ': ' + str(prefix))
        if verbose:
            print('PACKAGE ' + name + ' -> ' + str(prefix))
    # Shared libraries and Python/CMake helpers can be wrong even when the
    # package index itself looks correct. Only reject known vehicle overlays.
    forbidden = {str(Path(plan['donor_sources_read_only']).resolve()),
                 str(Path(plan['calibrated_profile_source']).resolve().parents[3])}
    for variable in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH',
                     'LD_LIBRARY_PATH', 'PYTHONPATH'):
        for value in os.environ.get(variable, '').split(os.pathsep):
            if value and any(inside(Path(value).resolve(), Path(old)) for old in forbidden):
                failures.append(variable + ' contains old workspace path: ' + value)
    if failures:
        raise RuntimeError('Workspace isolation failed. Open tools/clean_shell.sh.\n' +
                           '\n'.join(sorted(set(failures))))
    if verbose:
        print('OK: package paths use only this workspace and /opt/ros/humble')


def verify_active_workspace():
    share = Path(get_package_prefix('racecar_bringup')).resolve()
    for candidate in (share,) + tuple(share.parents):
        if (candidate / 'STANDALONE.json').is_file():
            verify_workspace(candidate)
            return
    raise RuntimeError('Standalone workspace marker missing; do not mix installed package versions')
