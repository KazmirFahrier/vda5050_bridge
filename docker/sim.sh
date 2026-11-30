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
#   docker/sim.sh fleet-nav2   the fleet manager driving two Nav2 robots in Gazebo
#   docker/sim.sh view         Nav2 and Gazebo with RViz, to watch in a browser
#   docker/sim.sh order        send the robot of `view` a VDA 5050 order to drive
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
    inside "bash $SRC/docker/desktop.sh"
    # A broker and the adapter, so that orders can be sent to the robot.
    inside "pgrep -x mosquitto >/dev/null || (mosquitto -p 1883 >/tmp/broker.log 2>&1 &)"
    docker exec -d "$NAME" bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; \
      sleep 20; ros2 launch vda5050_nav2_adapter adapter.launch.py >/tmp/adapter.log 2>&1"
    # AMCL has to be told where the robot stands (it is spawned at -2.0, -0.5),
    # and soon: Nav2 gives up if it is not localised within a minute.
    docker exec -d "$NAME" bash -c "source /opt/ros/jazzy/setup.bash; \
      for i in \$(seq 1 12); do sleep 10; timeout 8 ros2 topic pub --once /initialpose \
      geometry_msgs/msg/PoseWithCovarianceStamped \
      '{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}'; done"
    echo "starting Nav2 with Gazebo and RViz; stop with Ctrl-C"
    inside "ros2 launch nav2_bringup tb3_simulation_launch.py headless:=${HEADLESS:-True} use_rviz:=True"
    ;;
  fleet-nav2)
    # VIEW=1 shows RViz on the browser desktop.
    if [ -n "${VIEW:-}" ]; then inside "bash $SRC/docker/desktop.sh"; fi
    inside "VIEW=${VIEW:-} TIME_SCALE=${TIME_SCALE:-4} python3 $SRC/vda5050_fleet/test/fleet_nav2_test.py"
    ;;
  order)
    inside "bash $SRC/docker/demo_order.sh"
    ;;
  shell)
    docker exec -it "$NAME" bash
    ;;
  down)
    docker rm -f "$NAME"
    ;;
  *)
    sed -n '5,19p' "$0" | sed 's/^# \{0,1\}//'
    exit 2
    ;;
esac
