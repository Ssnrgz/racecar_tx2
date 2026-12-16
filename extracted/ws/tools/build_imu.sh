#!/usr/bin/env bash
set -eo pipefail
RACECAR_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec /usr/bin/python3 "$RACECAR_WORKSPACE/tools/clean_env.py" build-imu
