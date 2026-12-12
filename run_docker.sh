#!/usr/bin/env bash
# Launch the ssnrgz/racecar_tx2:latest container on Jetson TX2 with full hardware access.
set -euo pipefail

IMAGE="${IMAGE:-ssnrgz/racecar_tx2:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-racecar_tx2}"

if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
  echo "Starting existing container '${CONTAINER_NAME}'..."
  docker start "${CONTAINER_NAME}" >/dev/null
  exec docker exec -it "${CONTAINER_NAME}" bash
fi

echo "Creating and starting container '${CONTAINER_NAME}' from '${IMAGE}'..."
exec docker run -it \
  --name "${CONTAINER_NAME}" \
  --privileged \
  --net=host \
  --ipc=host \
  -v /dev:/dev \
  -e ROS_DOMAIN_ID=17 \
  "${IMAGE}" bash
