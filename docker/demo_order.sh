#!/usr/bin/env bash
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# Sends one VDA 5050 order to the simulated robot, as master control would:
# drive from where it stands at A (-2.0, -0.5) along the west side of the
# TurtleBot3 world to C (-2.0, 0.5), and then to D (0.55, -0.55), between
# the pillars. Run inside the container while `sim.sh view` is up.
set -euo pipefail
PREFIX="uagv/v2/acme/amr-001"
ORDER_ID="demo-$(date +%s)"
node() {  # node <id> <sequenceId> <x> <y>
  echo "{\"nodeId\":\"$1\",\"sequenceId\":$2,\"released\":true,\"actions\":[],\"nodePosition\":{\"x\":$3,\"y\":$4,\"mapId\":\"map\",\"allowedDeviationXY\":0.6}}"
}
edge() {  # edge <id> <sequenceId> <from> <to>
  echo "{\"edgeId\":\"$1\",\"sequenceId\":$2,\"released\":true,\"startNodeId\":\"$3\",\"endNodeId\":\"$4\",\"actions\":[]}"
}
mosquitto_pub -t "${PREFIX}/order" -m "{\"headerId\":1,\"timestamp\":\"$(date -u +%Y-%m-%dT%H:%M:%S.000Z)\",\"version\":\"2.0.0\",\"manufacturer\":\"acme\",\"serialNumber\":\"amr-001\",\"orderId\":\"${ORDER_ID}\",\"orderUpdateId\":0,\"nodes\":[$(node A 0 -2.0 -0.5),$(node C 2 -2.0 0.5),$(node D 4 0.55 -0.55)],\"edges\":[$(edge AC 1 A C),$(edge CD 3 C D)]}"
echo "sent order ${ORDER_ID}: A -> C -> D. Watch it in RViz, or:"
echo "  mosquitto_sub -t '${PREFIX}/state' | cut -c1-300"
