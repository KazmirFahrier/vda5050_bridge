# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# ROS 2 Jazzy with Nav2, Gazebo, a broker and a browser-visible desktop: what
# is needed to build this repository and run its simulations on a machine
# that has only Docker (a Mac, for example). Build from the repository root:
#
#   docker build -f docker/Dockerfile -t vda5050-sim:jazzy .
FROM ros:jazzy

COPY . /tmp/source
RUN bash /tmp/source/docker/install.sh /tmp/source \
  && install -m 755 /tmp/source/docker/desktop.sh /usr/local/bin/desktop \
  && rm -rf /tmp/source

ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1
WORKDIR /ws
RUN echo 'source /opt/ros/jazzy/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' \
  >> /root/.bashrc
CMD ["sleep", "infinity"]
