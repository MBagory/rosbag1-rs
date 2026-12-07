#!/usr/bin/env bash
# Regenerates tests/data/ with ROS Noetic, in Docker. The bags recorded by `rosbag record`
# differ at every run (times, how far the killed recorder got): commit them with their
# expected values, never edit either by hand.
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image="${ROS1_IMAGE:-ros:noetic-ros-base}"

rm -rf "$repo/tests/data"
mkdir -p "$repo/tests/data"
docker run --rm \
  --volume "$repo:/work" \
  --workdir /work \
  "$image" \
  bash -c "
    set -euo pipefail
    apt-get update -qq
    apt-get install -y -qq --no-install-recommends ros-noetic-roslz4 ros-noetic-std-msgs ros-noetic-sensor-msgs \
      ros-noetic-geometry-msgs ros-noetic-diagnostic-msgs ros-noetic-tf2-msgs ros-noetic-visualization-msgs \
      ros-noetic-rosgraph-msgs ros-noetic-rosbag >/dev/null
    source /opt/ros/noetic/setup.bash
    python3 scripts/generate.py tests/data
    chown -R $(id -u):$(id -g) tests/data
  "
