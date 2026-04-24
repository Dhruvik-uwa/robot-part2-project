#!/usr/bin/env bash
set -euo pipefail

IMAGE="${IMAGE:-team15_pioneer_dev:latest}"
WORKSPACE="${WORKSPACE:-$HOME/pioneer_container/ros2_ws}"
CONTAINER_NAME="${CONTAINER_NAME:-team15_pioneer_dev}"

mkdir -p "$WORKSPACE/captured_objects"

docker run --rm -it \
  --name "$CONTAINER_NAME" \
  --network host \
  --privileged \
  -e DISPLAY="${DISPLAY:-}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v /dev:/dev \
  -v "$WORKSPACE:/root/ros2_ws" \
  "$IMAGE" \
  bash
