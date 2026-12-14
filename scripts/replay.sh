#!/usr/bin/env bash
set -euo pipefail
[[ $# -eq 1 ]] || { echo 'Usage: replay.sh /data/BAG_DIRECTORY' >&2; exit 2; }
# Run perception in a separate container with use_sim_time:=true first.
# Exclude stored derived topics so reprocessing has a single publisher.
prefix="${CAMERA_NAMESPACE:-/sensors/camera_front}"
exec ros2 bag play "$1" --clock --topics \
  "$prefix/image_raw/compressed" "$prefix/camera_info" /tf /tf_static
