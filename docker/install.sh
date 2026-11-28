#!/usr/bin/env bash
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# Everything the simulations need, on top of the image ros:jazzy. Used by the
# Dockerfile. Takes the path of a copy of this repository, from which the ROS
# dependencies of the packages are read.
set -euo pipefail
SOURCE="${1:?usage: install.sh <path of the repository>}"
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y --no-install-recommends \
  libmosquitto-dev mosquitto mosquitto-clients ninja-build \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-loopback-sim ros-jazzy-nav2-minimal-tb3-sim \
  ros-jazzy-rviz2 \
  xvfb x11vnc novnc websockify fluxbox xterm \
  mesa-utils libgl1-mesa-dri libegl1 \
  curl less nano

rosdep update --rosdistro jazzy
rosdep install --from-paths "$SOURCE" --ignore-src -y --rosdistro jazzy

rm -rf /var/lib/apt/lists/*
