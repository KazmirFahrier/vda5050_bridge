#!/usr/bin/env bash
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
#
# End-to-end test of the adapter executable.
#
# Real: the adapter node (started through its launch file), a Mosquitto
#       broker, tf2, the ROS 2 action protocol.
# Fake: Nav2 (fake_nav2_server.py succeeds every goal after a few seconds) and
#       the robot pose (a static transform map -> base_link at the origin).
#
# Besides the normal message flow it covers
#   - an order that is cancelled before Nav2 has answered the goal request
#   - Nav2 dying in the middle of a drive
#   - orders with the retain flag, which must not be carried out
# and three connection events:
#   - the broker dies and comes back while an order is being driven
#   - the adapter is stopped cleanly (must announce OFFLINE)
#   - the adapter is killed (the broker must publish the last will)
# and finally the lifecycle: the node is started inactive and driven through
# configure / activate / deactivate / cleanup from outside, as a lifecycle
# manager would.
#
# This script plays master control with mosquitto_pub and checks what the
# vehicle publishes. Run it with ROS 2 and the workspace sourced.

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PREFIX="uagv/v2/acme/amr-001"
PKG_PREFIX="$(ros2 pkg prefix vda5050_nav2_adapter)"
PARAMS="${PKG_PREFIX}/share/vda5050_nav2_adapter/config/adapter.yaml"
ADAPTER_BIN="${PKG_PREFIX}/lib/vda5050_nav2_adapter/vda5050_adapter"
LOG="$(mktemp)"
HEADER='"headerId":1,"timestamp":"2026-01-01T00:00:00.000Z","version":"2.0.0","manufacturer":"acme","serialNumber":"amr-001"'

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do kill "$pid" 2>/dev/null; done
  # "ros2 run" and "ros2 launch" start the real program as a child, which the
  # kill above does not reach. Left behind, the transform publisher would
  # tell the next test in the same container that the robot is at (0, 0).
  pkill -f "tf2_ros/static_transform_publisher" 2>/dev/null
  pkill -f "vda5050_nav2_adapter/vda5050_adapter" 2>/dev/null
  return 0
}
trap cleanup EXIT

fail() {
  echo "FAIL: $1"
  echo "---- last messages seen on ${PREFIX}/# ----"
  tail -n 15 "$LOG" | cut -c1-600
  exit 1
}

# wait_for <description> <timeout seconds> <extended regex matched against "topic payload" lines>
wait_for() {
  local description="$1" timeout="$2" pattern="$3"
  for _ in $(seq 1 $((timeout * 5))); do
    if grep -Eq "$pattern" "$LOG"; then
      echo "ok: $description"
      return 0
    fi
    sleep 0.2
  done
  fail "$description (no message matched: $pattern)"
}

# Like wait_for, but only looks at messages recorded after `mark` was called.
MARK=0
mark() { MARK=$(wc -l <"$LOG"); }
wait_for_new() {
  local description="$1" timeout="$2" pattern="$3"
  for _ in $(seq 1 $((timeout * 5))); do
    if tail -n +"$((MARK + 1))" "$LOG" | grep -Eq "$pattern"; then
      echo "ok: $description"
      return 0
    fi
    sleep 0.2
  done
  fail "$description (no new message matched: $pattern)"
}

BROKER_LOG="$(mktemp)"
start_broker() { mosquitto -v -p 1883 >>"$BROKER_LOG" 2>&1 & BROKER_PID=$!; PIDS+=("$BROKER_PID"); sleep 1; }
start_recorder() { mosquitto_sub -v -t "${PREFIX}/#" >>"$LOG" & RECORDER_PID=$!; PIDS+=("$RECORDER_PID"); }

send() {  # send <topic> <payload>
  mosquitto_pub -t "${PREFIX}/$1" -m "$2"
}

echo "== starting broker, recorder, fake robot =="
start_broker
start_recorder
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id base_link \
  >/dev/null 2>&1 & PIDS+=($!)
# Each "drive" takes 4 s, long enough to take the broker away in the middle.
NAV_LOG="$(mktemp)"
start_nav() {
  FAKE_NAV_DELAY=4 python3 "${HERE}/fake_nav2_server.py" >>"$NAV_LOG" & NAV_PID=$!
  PIDS+=("$NAV_PID")
}
start_nav

echo "== starting adapter through its launch file =="
ros2 launch vda5050_nav2_adapter adapter.launch.py params_file:="$PARAMS" & ADAPTER_PID=$!
PIDS+=("$ADAPTER_PID")

wait_for "vehicle announces ONLINE" 20 \
  "^${PREFIX}/connection .*\"connectionState\":\"ONLINE\""
wait_for "a state message follows the connection" 10 \
  "^${PREFIX}/state "
wait_for "pose from tf2 appears in visualization" 20 \
  "^${PREFIX}/visualization .*\"positionInitialized\":true"

echo "== instant action: stateRequest =="
send instantActions "{${HEADER},\"actions\":[{\"actionType\":\"stateRequest\",\"actionId\":\"s1\",\"blockingType\":\"NONE\"}]}"
wait_for "stateRequest is answered with a state" 10 \
  "^${PREFIX}/state .*\"actionId\":\"s1\",\"actionStatus\":\"FINISHED\""

echo "== order: N0 -> N1, driven through the NavigateToPose action =="
send order "{${HEADER},\"orderId\":\"o1\",\"orderUpdateId\":0,\"nodes\":[\
{\"nodeId\":\"N0\",\"sequenceId\":0,\"released\":true,\"actions\":[],\"nodePosition\":{\"x\":0,\"y\":0,\"mapId\":\"map\"}},\
{\"nodeId\":\"N1\",\"sequenceId\":2,\"released\":true,\"actions\":[],\"nodePosition\":{\"x\":1,\"y\":0,\"mapId\":\"map\"}}],\
\"edges\":[{\"edgeId\":\"E0\",\"sequenceId\":1,\"released\":true,\"startNodeId\":\"N0\",\"endNodeId\":\"N1\",\"actions\":[]}]}"
wait_for "order accepted and vehicle driving" 10 \
  "^${PREFIX}/state .*\"driving\":true.*\"orderId\":\"o1\""
wait_for "order completed at N1 with no errors" 15 \
  "^${PREFIX}/state .*\"driving\":false.*\"errors\":\\[\\].*\"lastNodeId\":\"N1\".*\"nodeStates\":\\[\\].*\"orderId\":\"o1\""

echo "== vehicle action forwarded over ROS topics =="
send instantActions "{${HEADER},\"actions\":[{\"actionType\":\"pick\",\"actionId\":\"a1\",\"blockingType\":\"HARD\"}]}"
wait_for "pick is handed to the robot" 10 \
  "^${PREFIX}/state .*\"actionId\":\"a1\",\"actionStatus\":\"INITIALIZING\""
ros2 topic pub --once /vda5050_adapter/action_status std_msgs/msg/String \
  '{data: "{\"actionId\":\"a1\",\"status\":\"FINISHED\",\"resultDescription\":\"ok\"}"}' >/dev/null
wait_for "robot's report reaches master control" 10 \
  "^${PREFIX}/state .*\"actionId\":\"a1\",\"actionStatus\":\"FINISHED\""

echo "== malformed order =="
send order "this is not json"
wait_for "malformed payload reported as validationError" 10 \
  "^${PREFIX}/state .*\"errorType\":\"validationError\""

echo "== factsheet on request =="
send instantActions "{${HEADER},\"actions\":[{\"actionType\":\"factsheetRequest\",\"actionId\":\"f1\",\"blockingType\":\"NONE\"}]}"
wait_for "factsheet published" 10 \
  "^${PREFIX}/factsheet .*\"typeSpecification\""

# order_from_n1 <order id> <x of the target>: a drive from N1, where the vehicle
# is, to a node N8. N1 has no coordinates; see the next section but one.
order_from_n1() {
  echo "{${HEADER},\"orderId\":\"$1\",\"orderUpdateId\":0,\"nodes\":[\
{\"nodeId\":\"N1\",\"sequenceId\":0,\"released\":true,\"actions\":[]},\
{\"nodeId\":\"N8\",\"sequenceId\":2,\"released\":true,\"actions\":[],\"nodePosition\":{\"x\":$2,\"y\":0,\"mapId\":\"map\"}}],\
\"edges\":[{\"edgeId\":\"E8\",\"sequenceId\":1,\"released\":true,\"startNodeId\":\"N1\",\"endNodeId\":\"N8\",\"actions\":[]}]}"
}
instant() {  # instant <action type> <action id>
  echo "{\"actionType\":\"$1\",\"actionId\":\"$2\",\"blockingType\":\"HARD\"}"
}

echo "== cancelled before Nav2 has answered the goal request =="
# The vehicle is paused, gets the order, and then stopPause and cancelOrder in
# one message: the goal is sent and withdrawn before any answer can arrive.
mark
send instantActions "{${HEADER},\"actions\":[$(instant startPause p1)]}"
wait_for_new "vehicle is paused" 10 "^${PREFIX}/state .*\"paused\":true"
send order "$(order_from_n1 withdrawn 8)"
wait_for_new "order accepted, not driving yet" 10 \
  "^${PREFIX}/state .*\"driving\":false.*\"orderId\":\"withdrawn\""
send instantActions "{${HEADER},\"actions\":[$(instant stopPause p2),$(instant cancelOrder c1)]}"
wait_for_new "cancelOrder is finished and the vehicle stands at N1" 10 \
  "^${PREFIX}/state .*\"actionId\":\"c1\",\"actionStatus\":\"FINISHED\".*\"driving\":false.*\"lastNodeId\":\"N1\""
sleep 5
grep -q "driving to (8.0, 0.0)" "$NAV_LOG" || fail "the goal never reached Nav2; this tested nothing"
grep -q "cancelled on the way to (8.0, 0.0)" "$NAV_LOG" \
  || fail "the robot drove on although its order was cancelled"
echo "ok: the goal was cancelled as soon as Nav2 had accepted it"

echo "== Nav2 dies during a drive =="
mark
send order "$(order_from_n1 orphaned 7)"
wait_for_new "vehicle is driving" 10 "^${PREFIX}/state .*\"driving\":true.*\"orderId\":\"orphaned\""
kill -9 "$NAV_PID"
# DDS takes up to 20 s to notice a participant that went without a word.
wait_for_new "the drive is reported as failed" 60 \
  "^${PREFIX}/state .*\"driving\":false.*\"errorDescription\":\"could not reach node 'N8': the Nav2 action server has disappeared\".*\"errorType\":\"navigationError\""
send instantActions "{${HEADER},\"actions\":[$(instant cancelOrder c2)]}"
wait_for_new "the order can be cancelled" 10 \
  "^${PREFIX}/state .*\"actionId\":\"c2\",\"actionStatus\":\"FINISHED\""
start_nav
sleep 8  # for the new one to start and the adapter to find it

echo "== broker outage while an order is being driven =="
# N1 has no coordinates here: the vehicle accepts it because it is the node it
# last reached (the fake robot pose never moves from the origin).
send order "{${HEADER},\"orderId\":\"o2\",\"orderUpdateId\":0,\"nodes\":[\
{\"nodeId\":\"N1\",\"sequenceId\":0,\"released\":true,\"actions\":[]},\
{\"nodeId\":\"N2\",\"sequenceId\":2,\"released\":true,\"actions\":[],\"nodePosition\":{\"x\":2,\"y\":0,\"mapId\":\"map\"}}],\
\"edges\":[{\"edgeId\":\"E1\",\"sequenceId\":1,\"released\":true,\"startNodeId\":\"N1\",\"endNodeId\":\"N2\",\"actions\":[]}]}"
wait_for "order o2 accepted and vehicle driving" 10 \
  "^${PREFIX}/state .*\"driving\":true.*\"orderId\":\"o2\""
kill "$BROKER_PID"
echo "   broker stopped; the drive finishes while the vehicle is offline"
sleep 7
if grep -Eq "^${PREFIX}/state .*\"lastNodeId\":\"N2\"" "$LOG"; then
  fail "arrival at N2 was reported before the broker went away; the outage tested nothing"
fi
mark
BROKER_MARK=$(wc -l <"$BROKER_LOG")
start_broker
# The recorder (mosquitto_sub) reconnects and resubscribes by itself.
echo "   broker restarted"
wait_for_new "vehicle reconnects by itself and announces ONLINE" 60 \
  "^${PREFIX}/connection .*\"connectionState\":\"ONLINE\""
send instantActions "{${HEADER},\"actions\":[{\"actionType\":\"stateRequest\",\"actionId\":\"s2\",\"blockingType\":\"NONE\"}]}"
wait_for_new "progress made offline is reported: o2 finished at N2, no errors" 15 \
  "^${PREFIX}/state .*\"actionId\":\"s2\",\"actionStatus\":\"FINISHED\".*\"driving\":false.*\"errors\":\[\].*\"lastNodeId\":\"N2\".*\"nodeStates\":\[\].*\"orderId\":\"o2\""

echo "== an order with the retain flag =="
mark
mosquitto_pub -r -t "${PREFIX}/order" -m "$(order_from_n1 kept 6 | sed 's/N1/N2/g')"
wait_for_new "sent while the vehicle is connected, it is like any other" 10 \
  "^${PREFIX}/state .*\"driving\":false.*\"lastNodeId\":\"N8\".*\"orderId\":\"kept\""

sleep 3
echo "   ---- what the restarted broker saw of the vehicle's client ----"
tail -n +"$((BROKER_MARK + 1))" "$BROKER_LOG" | grep -E "acme-amr-001" | grep -vE "PUBLISH|PINGREQ|PINGRESP|PUBACK|SUBACK" | cut -c1-200 | head -n 30
echo "   ---- connection topic since the restart ----"
tail -n +"$((MARK + 1))" "$LOG" | grep "^${PREFIX}/connection " | cut -c1-200
if tail -n +"$((MARK + 1))" "$LOG" | grep -q "CONNECTIONBROKEN"; then
  fail "the vehicle's connection broke again after it had reconnected"
fi
echo "ok: one clean reconnect, no CONNECTIONBROKEN"

echo "== clean shutdown (SIGINT) =="
mark
# Signal the node itself, as Ctrl-C in its terminal would. (A background
# `ros2 launch` in a non-interactive shell does not react to SIGINT.)
NODE_PID="$(pgrep -f "lib/vda5050_nav2_adapter/vda5050_adapter" | head -n 1)"
[ -n "$NODE_PID" ] || fail "adapter process not found"
kill -INT "$NODE_PID"
wait_for_new "vehicle announces OFFLINE before leaving" 10 \
  "^${PREFIX}/connection .*\"connectionState\":\"OFFLINE\""
sleep 2
if tail -n +"$((MARK + 1))" "$LOG" | grep -q "CONNECTIONBROKEN"; then
  fail "last will was published on a clean shutdown"
fi
echo "ok: last will not triggered"

echo "== crash: the adapter is killed without warning =="
mark
"$ADAPTER_BIN" --ros-args --params-file "$PARAMS" & CRASH_PID=$!
PIDS+=("$CRASH_PID")
wait_for_new "vehicle is ONLINE again" 20 \
  "^${PREFIX}/connection .*\"connectionState\":\"ONLINE\""
wait_for_new "the order that the broker had kept is refused" 10 \
  "^${PREFIX}/state .*\"errorDescription\":\"retained message ignored.*\"orderId\":\"\""
mosquitto_pub -r -n -t "${PREFIX}/order"  # take it off the broker again
kill -9 "$CRASH_PID"
wait_for_new "broker publishes the last will: CONNECTIONBROKEN" 30 \
  "^${PREFIX}/connection .*\"connectionState\":\"CONNECTIONBROKEN\""

echo "== lifecycle transitions driven from outside =="
transition() {  # transition <name>
  ros2 lifecycle set /vda5050_adapter "$1" 2>&1 | grep -q "Transitioning successful" \
    || fail "lifecycle transition '$1' was not successful"
}
expect_connection() {  # expect_connection <description> <ONLINE|OFFLINE>
  wait_for_new "$1" 20 "^${PREFIX}/connection .*\"connectionState\":\"$2\""
}
"$ADAPTER_BIN" --ros-args --params-file "$PARAMS" -p autostart:=false & MANAGED_PID=$!
PIDS+=("$MANAGED_PID")
for _ in $(seq 1 50); do
  ros2 lifecycle get /vda5050_adapter 2>/dev/null | grep -q "^unconfigured" && break
  sleep 0.2
done

mark
transition configure
sleep 2
if tail -n +"$((MARK + 1))" "$LOG" | grep -q "\"connectionState\":\"ONLINE\""; then
  fail "node went ONLINE on configure; it must wait for activate"
fi
echo "ok: configure alone does not connect"
transition activate
expect_connection "activate: ONLINE" ONLINE
mark
transition deactivate
expect_connection "deactivate: OFFLINE" OFFLINE
mark
transition activate
expect_connection "activate again: ONLINE" ONLINE
mark
transition deactivate
expect_connection "deactivate again: OFFLINE" OFFLINE
transition cleanup
mark
transition configure
transition activate
expect_connection "configure and activate after cleanup: ONLINE" ONLINE
mark
kill -INT "$MANAGED_PID"
expect_connection "SIGINT while active: OFFLINE" OFFLINE

echo "PASS: integration test"
exit 0
