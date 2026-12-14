#!/usr/bin/env bash
set -euo pipefail
prefix="${CAMERA_NAMESPACE:-/sensors/camera_front}"
name="${RUN_NAME:-g9_camera_front_$(date -u +%Y%m%dT%H%M%SZ)_percurso01}"
[[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || { echo 'Invalid RUN_NAME' >&2; exit 2; }
[[ ! -e "/data/$name" ]] || { echo 'Bag already exists' >&2; exit 2; }
ros2 run g9_camera preflight
exec ros2 bag record -s mcap -o "/data/$name" \
  --qos-profile-overrides-path /opt/g9/config/qos_record.yaml \
  "$prefix/image_raw/compressed" "$prefix/camera_info" /tf /tf_static \
  /perception/camera_front/lane_path /perception/camera_front/lane_pixels /perception/camera_front/detections
