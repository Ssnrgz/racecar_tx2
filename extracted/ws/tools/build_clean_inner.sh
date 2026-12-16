#!/usr/bin/env bash
set -eo pipefail
RACECAR_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [ "${RACECAR_CLEAN_ENV_WORKSPACE:-}" != "$RACECAR_WORKSPACE" ]; then
  echo "Use tools/build_tx2.sh to build without the old overlay." >&2
  exit 2
fi
cd "$RACECAR_WORKSPACE"
mapfile -t RACECAR_PACKAGES < <(python3 -c 'import json; print("\n".join(json.load(open("STANDALONE.json"))["local_packages"]))')
if [ "${#RACECAR_PACKAGES[@]}" -lt 6 ]; then
  echo "Invalid standalone package plan." >&2
  exit 2
fi
RACECAR_CMAKE_OPTIONS=()
case "${1:-all}" in
  all) ;;
  imu)
    RACECAR_PACKAGES=(racecar_sensors racecar_bringup)
    # Copied source archives can carry timestamps older than existing objects.
    # Recompile the selected CMake package instead of trusting incremental mtimes.
    RACECAR_CMAKE_OPTIONS=(--cmake-clean-first --cmake-force-configure)
    echo "IMU build: clean CMake targets and verify the installed driver revision.";;
  *) echo "Build selection must be all or imu." >&2; exit 2;;
esac
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
echo "Build: $(uname -m), Release, sequential packages, at most two compiler jobs."
echo "ROS base: /opt/ros/humble. No ros2_ws or previous racecar_tx2_ws setup is sourced."
colcon --log-base "$RACECAR_WORKSPACE/log" build \
  --base-paths "$RACECAR_WORKSPACE/src" \
  --build-base "$RACECAR_WORKSPACE/build" \
  --install-base "$RACECAR_WORKSPACE/install" \
  --executor sequential --packages-select "${RACECAR_PACKAGES[@]}" \
  "${RACECAR_CMAKE_OPTIONS[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF
source "$RACECAR_WORKSPACE/install/local_setup.bash"
if [ "${1:-all}" = imu ]; then
  python3 - "$RACECAR_WORKSPACE/install/racecar_sensors/lib/racecar_sensors/bno055_uart" <<'PY'
from pathlib import Path
import sys
program = Path(sys.argv[1])
if b'BNO055 build: dual-imu-uart-r3' not in program.read_bytes():
    raise SystemExit('FAIL: installed IMU driver is stale; build is not accepted.')
print('OK: installed IMU driver revision dual-imu-uart-r3')
PY
fi
python3 "$RACECAR_WORKSPACE/tools/check_overlay.py" "$RACECAR_WORKSPACE"
echo "Build complete. No vehicle processes were started."
