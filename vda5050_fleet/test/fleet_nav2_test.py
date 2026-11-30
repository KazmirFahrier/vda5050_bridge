#!/usr/bin/env python3
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
"""
The fleet manager driving real Nav2 robots: both halves of the repository.

Real: the fleet manager program, a Mosquitto broker, and for each robot the
      VDA 5050 adapter and a complete Nav2 stack (AMCL, planner, controller,
      behaviour tree) in its own namespace.
Simulated: the robots and their lidars, by Gazebo. All robots are in one
      world, so each one's lidar sees the others.

Two TurtleBot3s start at opposite corners of a small roadmap between the
pillars of the TurtleBot3 world. Five rounds of two tasks each: swap
corners and back, a stop that lies on the other robot's way, two
neighbours changing places, and home. The fleet manager must take them
past each other. The script records where every robot says it is and
fails if two ever come too close.

Needs a sourced ROS 2 workspace with this repository built, Nav2 and
nav2_minimal_tb3_sim. There is no window to watch: see the note on the
simulation clock in docs/testing.md.
"""

import itertools
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

API = 'fleet/v1'
ROBOTS = {'robot1': ('S1', -1.65, -0.55, 0.0), 'robot2': ('N4', 1.65, 0.55, 3.14159)}
RADIUS = 0.15            # TurtleBot3 burger: 0.105 m, rounded up
ATTACH = 0.35            # Nav2 stops within 0.25 m of a goal; AMCL adds its error
MARGIN = 0.2
# The fleet manager keeps what two robots hold at least this far apart:
CLEARANCE = 2 * RADIUS + max(MARGIN, 2 * ATTACH)
# Each robot may be ATTACH away from where it is held to be, and positions are
# reported five times a second, each robot on its own clock.
CLOSEST_ALLOWED = CLEARANCE - 2 * ATTACH - 0.1
SCALE = float(os.environ.get('TIME_SCALE', '4'))  # the simulation is slower than real time


def prefix(package):
    return subprocess.check_output(['ros2', 'pkg', 'prefix', package], text=True).strip()


class Watcher:
    """Reads everything on the broker and keeps what the test asks about."""

    def __init__(self):
        self.lock = threading.Lock()
        self.status = None
        self.responses = {}
        self.events = []
        self.positions = {}
        self.closest = (1e9, '')
        self.process = subprocess.Popen(
            ['mosquitto_sub', '-v', '-t', '#'], stdout=subprocess.PIPE, text=True)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            topic, _, payload = line.rstrip('\n').partition(' ')
            try:
                message = json.loads(payload)
            except ValueError:
                continue
            with self.lock:
                if topic == API + '/state':
                    self.status = message
                elif topic == API + '/response':
                    self.responses[message.get('requestId', '')] = message
                elif topic == API + '/events':
                    self.events.append(message)
                elif topic.endswith('/visualization') and 'agvPosition' in message:
                    self._moved(topic.split('/')[3], message['agvPosition'])

    def _moved(self, serial, position):
        if not position.get('positionInitialized'):
            return  # no transform yet: the coordinates mean nothing
        self.positions[serial] = (position['x'], position['y'])
        for a, b in itertools.combinations(sorted(self.positions), 2):
            distance = math.dist(self.positions[a], self.positions[b])
            if distance < self.closest[0]:
                self.closest = (
                    distance,
                    f'{a} at ({self.positions[a][0]:.2f}, {self.positions[a][1]:.2f}) and '
                    f'{b} at ({self.positions[b][0]:.2f}, {self.positions[b][1]:.2f})')

    def get(self, reader):
        with self.lock:
            return reader(self)


class Test:
    def __init__(self):
        self.processes = {}
        self.logs = tempfile.mkdtemp(prefix='fleet_nav2_test_')
        self.request = 0
        self.watcher = None

    # ---------------------------------------------------------- processes ----

    def start(self, name, command, env=None):
        log = open(os.path.join(self.logs, name + '.log'), 'a')
        self.processes[name] = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def stop_all(self):
        for process in self.processes.values():
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        deadline = time.time() + 15
        for process in self.processes.values():
            try:
                process.wait(timeout=max(0.1, deadline - time.time()))
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
        for pattern in ('gz sim', 'component_container', 'parameter_bridge',
                        'robot_state_publisher/robot_state_publisher', 'Xvfb :99'):
            subprocess.run(['pkill', '-f', pattern], check=False)
        if self.watcher:
            self.watcher.process.kill()

    # ------------------------------------------------------------ helpers ----

    def fail(self, text):
        print('FAIL: ' + text)
        status = self.watcher.get(lambda w: w.status) if self.watcher else None
        print('---- last state of the fleet ----')
        print(json.dumps(status, indent=1)[:5000])
        print('---- last events ----')
        for event in (self.watcher.get(lambda w: w.events[-40:]) if self.watcher else []):
            print(f"  [{event['time']:8.2f}] {event['kind']} {event['vehicle']} {event['text']}")
        for name in ('fleet_manager', 'adapter_robot1', 'adapter_robot2', 'simulation'):
            log = os.path.join(self.logs, name + '.log')
            if os.path.exists(log):
                print(f'---- {name} (end) ----')
                print(''.join(line[:300] for line in open(log).readlines()[-25:]))
        self.stop_all()
        sys.exit(1)

    def wait(self, what, condition, timeout):
        deadline = time.time() + timeout * SCALE
        while time.time() < deadline:
            try:
                if condition():
                    print('ok: ' + what, flush=True)
                    return
            except (KeyError, TypeError, IndexError):
                pass
            time.sleep(0.2)
        self.fail(what)

    def command(self, body):
        self.request += 1
        request_id = f'r{self.request}'
        body = dict(body, requestId=request_id)
        subprocess.run(
            ['mosquitto_pub', '-t', API + '/command', '-m', json.dumps(body)], check=True)
        deadline = time.time() + 10
        while time.time() < deadline:
            response = self.watcher.get(lambda w: w.responses.get(request_id))
            if response is not None:
                return response
            time.sleep(0.05)
        self.fail(f'no response to {body}')

    def submit(self, node, vehicle):
        response = self.command(
            {'command': 'submit', 'stops': [{'node': node}], 'vehicle': vehicle})
        if not response.get('ok'):
            self.fail(f'task refused: {response}')
        return response['taskId']

    def vehicle(self, serial):
        for item in self.watcher.get(lambda w: w.status)['vehicles']:
            if item['serialNumber'] == serial:
                return item
        return {}

    def state_of(self, task_id):
        for item in self.watcher.get(lambda w: w.status)['tasks']:
            if item['taskId'] == task_id:
                return item['state']
        return None

    def nav2_active(self, robot):
        try:
            out = subprocess.run(
                ['ros2', 'lifecycle', 'get', f'/{robot}/bt_navigator'],
                capture_output=True, text=True, timeout=20).stdout
        except subprocess.TimeoutExpired:
            return False
        return out.startswith('active')

    def set_initial_pose(self, robot):
        _, x, y, yaw = ROBOTS[robot]
        pose = (f'{{header: {{frame_id: map}}, pose: {{pose: {{position: {{x: {x}, y: {y}}}, '
                f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}}}}}')
        subprocess.run(
            ['ros2', 'topic', 'pub', '--once', f'/{robot}/initialpose',
             'geometry_msgs/msg/PoseWithCovarianceStamped', pose],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30, check=False)

    def swap(self, round_name, targets):
        tasks = [self.submit(node, robot) for robot, node in targets.items()]
        self.wait(
            f'{round_name}: both tasks are finished',
            lambda: all(self.state_of(task) == 'FINISHED' for task in tasks), 300)
        for robot, node in targets.items():
            if self.vehicle(robot).get('node') != node:
                self.fail(f'{robot} is at {self.vehicle(robot).get("node")}, not at {node}')
        positions = self.watcher.get(lambda w: dict(w.positions))
        closest, pair = self.watcher.get(lambda w: w.closest)
        where = ', '.join(f'{r} ({p[0]:.2f}, {p[1]:.2f})' for r, p in sorted(positions.items()))
        print(f'   now at: {where}; closest approach so far {closest:.2f} m', flush=True)

    # ---------------------------------------------------------------- run ----

    def run(self):
        fleet_prefix = prefix('vda5050_fleet')
        roadmap = os.path.join(
            fleet_prefix, 'share', 'vda5050_fleet', 'config', 'tb3_sandbox_roadmap.json')

        self.start('broker', ['mosquitto', '-p', '1883'])
        time.sleep(1.0)
        self.watcher = Watcher()

        robots = '; '.join(
            f'{name}={{x: {x}, y: {y}, yaw: {yaw}}}' for name, (_, x, y, yaw) in ROBOTS.items())
        launch = ['ros2', 'launch', 'nav2_bringup', 'cloned_multi_tb3_simulation_launch.py',
                  f'robots:={robots}', 'autostart:=True', 'use_rviz:=False']
        env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE='1')
        launch = ['xvfb-run', '-a'] + launch  # Gazebo renders the lidars with OpenGL
        print('== starting Gazebo and one Nav2 stack per robot ==', flush=True)
        self.start('simulation', launch, env)

        deadline = time.time() + 150 * SCALE
        active = set()
        while len(active) < len(ROBOTS):
            if time.time() > deadline:
                self.fail(f'Nav2 did not become active for all robots (active: {sorted(active)})')
            for robot in ROBOTS:
                if robot not in active:
                    # AMCL has to be told where the robot stands before Nav2 can start.
                    self.set_initial_pose(robot)
                    if self.nav2_active(robot):
                        active.add(robot)
                        print(f'ok: Nav2 of {robot} is active', flush=True)
            time.sleep(3)

        print('== starting one adapter per robot and the fleet manager ==', flush=True)
        # The adapter's stock parameters, except that positions are reported
        # five times a second, so that the distance check sees enough.
        stock = os.path.join(
            prefix('vda5050_nav2_adapter'), 'share', 'vda5050_nav2_adapter', 'config',
            'adapter.yaml')
        params = os.path.join(self.logs, 'adapter.yaml')
        with open(stock) as source, open(params, 'w') as target:
            text = source.read()
            if 'visualization_interval_s: 1.0' not in text:
                self.fail('the adapter parameter file has changed; adjust this test')
            target.write(text.replace(
                'visualization_interval_s: 1.0', 'visualization_interval_s: 0.2'))
        for robot in ROBOTS:
            self.start('adapter_' + robot, [
                'ros2', 'launch', 'vda5050_nav2_adapter', 'adapter.launch.py',
                f'params_file:={params}', f'namespace:={robot}', f'serial_number:={robot}'])
        # The adapters run on the wall clock on purpose. Nav2's multi-robot
        # launch bridges the simulation clock once per robot; on a loaded
        # machine the two streams interleave out of order, every node on
        # simulation time sees time jump back and empties its transform
        # buffer, and an adapter that has just lost its transforms cannot
        # say where the robot is. The adapter only ever asks for the latest
        # transform, so it does not need the simulation clock.
        self.start('fleet_manager', [
            os.path.join(fleet_prefix, 'lib', 'vda5050_fleet', 'fleet_manager'),
            '--roadmap', roadmap, '--vehicle-radius', str(RADIUS),
            '--safety-margin', str(MARGIN), '--attach-tolerance', str(ATTACH),
            '--default-speed', '0.2', '--state-timeout', '120', '--status-interval', '0.5'])

        self.wait(
            'the fleet manager has found both robots at their nodes',
            lambda: all(
                self.vehicle(r).get('available') and self.vehicle(r).get('node') == ROBOTS[r][0]
                for r in ROBOTS), 60)

        # 1, 2: across the whole roadmap and back. There is room for each robot
        # to take its own row.
        self.swap('swap corners', {'robot1': 'N4', 'robot2': 'S1'})
        self.swap('swap back', {'robot1': 'S1', 'robot2': 'N4'})
        # 3: one robot's stop lies on the other one's way: it may only enter
        # after the other has passed.
        self.swap("stop on the other one's way", {'robot1': 'S3', 'robot2': 'S2'})
        # 4: neighbours change places. They cannot pass through each other;
        # one has to go round by the other row.
        self.swap('neighbours change places', {'robot1': 'S2', 'robot2': 'S3'})
        # 5: and home.
        self.swap('home', {'robot1': 'S1', 'robot2': 'N4'})

        status = self.watcher.get(lambda w: w.status)
        print(f"   {status['stats']}")
        if status['stats']['invalidPlans'] != 0:
            self.fail('the planner produced a plan that failed its own check')
        if status['stats']['tasksFinished'] != 10 or status['stats']['tasksFailed'] != 0:
            self.fail(f"wrong task counts: {status['stats']}")
        closest, pair = self.watcher.get(lambda w: w.closest)
        print(f'closest approach: {closest:.2f} m ({pair}); '
              f'the fleet manager aims for {CLEARANCE:.2f} m, '
              f'the test allows {CLOSEST_ALLOWED:.2f} m')
        if closest < CLOSEST_ALLOWED:
            self.fail(f'{pair} came within {closest:.2f} m of each other')
        print('ok: the robots were kept apart')
        events = self.watcher.get(lambda w: [e['kind'] for e in w.events])
        for kind in ('navigation_failed', 'claim_conflict', 'vehicle_out_of_service'):
            if kind in events:
                print(f'note: {events.count(kind)} x {kind}')
        self.stop_all()
        print('PASS')


if __name__ == '__main__':
    test = Test()
    try:
        test.run()
    except KeyboardInterrupt:
        test.stop_all()
        sys.exit(130)
