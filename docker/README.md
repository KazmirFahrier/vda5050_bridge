# Running the simulations in a container

For a machine that has Docker and no ROS (a Mac, for example). The image is
ROS 2 Jazzy with Nav2, Gazebo, a Mosquitto broker and a desktop that a web
browser can show.

```bash
docker/sim.sh image     # once: builds vda5050-sim:jazzy, about 5 GB
docker/sim.sh up        # starts the container with this repository mounted
docker/sim.sh build     # colcon build, inside
```

Then any of:

| Command | What runs |
|---|---|
| `docker/sim.sh test` | Unit tests and linters of all packages |
| `docker/sim.sh fleet` | The fleet manager, a broker and four simulated vehicles (the fleet system test) |
| `docker/sim.sh nav2` | The adapter driving real Nav2, robot simulated by Nav2's loopback simulator |
| `docker/sim.sh gazebo` | The same in Gazebo: lidar, AMCL, obstacles |
| `docker/sim.sh fleet-nav2` | The fleet manager driving two Nav2 robots in Gazebo through two adapters. `VIEW=1` shows RViz on the browser desktop |
| `docker/sim.sh view` | Nav2 and Gazebo with RViz on the browser desktop, to watch and click goals |
| `docker/sim.sh order` | While `view` runs: sends the robot a VDA 5050 order (A to C to D, between the pillars) |
| `docker/sim.sh shell` | A shell in the container |
| `docker/sim.sh down` | Stops and removes the container |

The desktop is at <http://localhost:6080/vnc.html?autoconnect=1&resize=scale>
once `view` has started it. `view` also starts a broker and the adapter and
tells AMCL where the robot stands, so after about two minutes the robot
accepts orders. `HEADLESS=False docker/sim.sh view` also opens the Gazebo
window.

Notes:

- The source is the directory on the host, so edits there are seen inside at
  once. Build results live in Docker volumes (`vda5050_build`,
  `vda5050_install`, `vda5050_log`), not in the source directory.
- There is no GPU in the container. Gazebo renders the lidar and the windows
  in software, which is slow: expect the simulation to run below real time.
- The image is built for the host's architecture; ROS 2 Jazzy has packages for
  both x86-64 and arm64.

The fleet demo also runs without a container on macOS (`brew install cmake
ninja mosquitto`), see [vda5050_fleet/README.md](../vda5050_fleet/README.md).
