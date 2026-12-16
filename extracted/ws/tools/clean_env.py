#!/usr/bin/env python3
"""Use only system Humble and this workspace; preserve selected hardware/session settings."""
import argparse
import os
from pathlib import Path


ENV_REVISION = '20261128-display1'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('build', 'build-imu', 'run', 'shell', 'check'))
    parser.add_argument('command', nargs=argparse.REMAINDER)
    options = parser.parse_args()
    workspace = Path(__file__).resolve().parents[1]
    if not (workspace / 'STANDALONE.json').is_file():
        parser.error('Prepare the standalone workspace first')
    if options.mode == 'run' and not options.command:
        parser.error('run requires a command')
    keep = ('HOME', 'USER', 'LOGNAME', 'TERM', 'LANG', 'LC_ALL', 'DISPLAY', 'XAUTHORITY',
            'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI',
            'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
            'CUDA_VISIBLE_DEVICES', 'NVIDIA_VISIBLE_DEVICES', 'NVIDIA_DRIVER_CAPABILITIES',
            'CUDA_HOME', 'CUDA_TOOLKIT_ROOT_DIR')
    environment = {name: os.environ[name] for name in keep if name in os.environ}
    # On this TX2, DISPLAY='' makes loading the ZED SDK exit with EGL errors;
    # removing it allows the SDK to load. Keep explicit nonempty displays intact.
    if environment.get('DISPLAY') == '':
        environment.pop('DISPLAY')
    environment.update(PATH='/usr/local/cuda/bin:/usr/sbin:/usr/bin:/sbin:/bin:/usr/local/sbin:/usr/local/bin',
                       SHELL='/bin/bash', PYTHONNOUSERSITE='1',
                       RACECAR_CLEAN_ENV_WORKSPACE=str(workspace),
                       RACECAR_CLEAN_ENV_REVISION=ENV_REVISION)
    # GPU/SDK libraries are system dependencies; inherited ROS overlay search paths are excluded.
    library_paths = [Path('/usr/local/cuda/lib64'), Path('/usr/local/zed/lib'),
                     Path('/usr/lib/aarch64-linux-gnu/tegra'), Path('/usr/lib/aarch64-linux-gnu/nvidia')]
    environment['LD_LIBRARY_PATH'] = ':'.join(str(path) for path in library_paths if path.is_dir())
    script = '''set -eo pipefail
workspace="$1"
mode="$2"
shift 2
source /opt/ros/humble/setup.bash
if [ "${DISPLAY+x}" = x ] && [ -z "$DISPLAY" ]; then unset DISPLAY; fi
if [ "$mode" = build ]; then
    exec /bin/bash "$workspace/tools/build_clean_inner.sh"
fi
if [ "$mode" = build-imu ]; then
    exec /bin/bash "$workspace/tools/build_clean_inner.sh" imu
fi
if [ ! -f "$workspace/install/local_setup.bash" ]; then
    echo "Build the clean workspace first." >&2
    exit 2
fi
source "$workspace/install/local_setup.bash"
if [ "${DISPLAY+x}" = x ] && [ -z "$DISPLAY" ]; then unset DISPLAY; fi
python3 "$workspace/tools/check_overlay.py" "$workspace"
case "$mode" in
    check) exit 0;;
    shell) cd "$workspace"; exec /bin/bash --noprofile --norc -i;;
    run) exec "$@";;
esac
'''
    argv = ['/bin/bash', '--noprofile', '--norc', '-c', script, 'racecar-clean',
            str(workspace), options.mode] + options.command
    os.execve('/bin/bash', argv, environment)


if __name__ == '__main__':
    main()
