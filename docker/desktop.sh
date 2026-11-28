#!/usr/bin/env bash
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# A desktop inside the container that a web browser can show: a virtual
# screen, a window manager, and noVNC on port 6080. RViz and the Gazebo
# window open on it. Rendering is done in software; there is no GPU here.
set -u
export DISPLAY=:1
if pgrep -x Xvfb >/dev/null; then
  echo "desktop already running: http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
  exit 0
fi
Xvfb :1 -screen 0 "${SCREEN:-1600x900x24}" >/tmp/xvfb.log 2>&1 &
sleep 1
fluxbox >/tmp/fluxbox.log 2>&1 &
x11vnc -display :1 -forever -shared -nopw -quiet -rfbport 5900 >/tmp/x11vnc.log 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5900 >/tmp/novnc.log 2>&1 &
sleep 1
echo "desktop: http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
