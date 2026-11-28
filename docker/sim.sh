#!/usr/bin/env bash
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# Run this repository's simulations in a container. Needs only Docker.
#
#   docker/sim.sh image        build the image (once; about 5 GB)
#   docker/sim.sh up           start the container, with this repository mounted
#   docker/sim.sh build        colcon build inside (results stay in Docker volumes)
#   docker/sim.sh test         colcon test: unit tests and linters
#   docker/sim.sh fleet        fleet manager, broker and four simulated vehicles
#   docker/sim.sh nav2         the adapter driving Nav2 with the loopback simulator
#   docker/sim.sh gazebo       the same in Gazebo, with lidar and AMCL
#   docker/sim.sh view         Nav2 and Gazebo with RViz, to watch in a browser
#   docker/sim.sh shell        a shell in the container
#   docker/sim.sh down         stop and remove the container
set -euo pipefail
IMAGE="${IMAGE:-vda5050-sim:jazzy}"
NAME="${NAME:-vda5050_sim}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
SRC=/ws/src/vda5050_bridge

inside() {  # run a command in the container, with ROS and the workspace set up
  docker exec -i "$NAME" bash -c \
    "source /opt/ros/jazzy/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; cd /ws; $1"
}

case "${1:-}" in
  image)
    docker build -f "$REPO/docker/Dockerfile" -t "$IMAGE" "$REPO"
    ;;
  up)
    if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
      echo "$NAME is already running"
    else
      docker rm -f "$NAME" >/dev/null 2>&1 || true
      docker run -d --name "$NAME" --shm-size 1g \
        -p 6080:6080 -p 8080:8080 \
        -v "$REPO":"$SRC" \
        -v vda5050_build:/ws/build -v vda5050_install:/ws/install -v vda5050_log:/ws/log \
        "$IMAGE" >/dev/null
      echo "$NAME started"
    fi
    ;;
  build)
    inside "colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release ${*:2}"
    ;;
  test)
    inside "colcon test ${*:2}; colcon test-result --verbose"
    ;;
  fleet)
    inside "python3 $SRC/vda5050_fleet/test/fleet_system_test.py \
      /ws/install/vda5050_fleet/lib/vda5050_fleet $SRC/vda5050_fleet/config/demo_roadmap.json"
    ;;
  nav2)
    inside "bash $SRC/vda5050_nav2_adapter/test/nav2_simulation_test.sh"
    ;;
  gazebo)
    inside "SIMULATOR=gazebo bash $SRC/vda5050_nav2_adapter/test/nav2_simulation_test.sh"
    ;;
  view)
    inside "desktop"
    echo "starting Nav2 with Gazebo and RViz; stop with Ctrl-C"
    inside "ros2 launch nav2_bringup tb3_simulation_launch.py headless:=${HEADLESS:-True} use_rviz:=True"
    ;;
  shell)
    docker exec -it "$NAME" bash
    ;;
  down)
    docker rm -f "$NAME"
    ;;
  *)
    sed -n '5,17p' "$0" | sed 's/^# \{0,1\}//'
    exit 2
    ;;
esac
