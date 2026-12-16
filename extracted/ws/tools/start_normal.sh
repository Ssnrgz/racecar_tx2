#!/usr/bin/env bash
set -eo pipefail
RACECAR_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec "$RACECAR_WORKSPACE/tools/racecar" normal "$@"
