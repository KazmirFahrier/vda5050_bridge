# Running the simulations in a container

For a machine that has Docker and no ROS (a Mac, for example). The image is
ROS 2 Jazzy with Nav2, Gazebo, a Mosquitto broker and a desktop that a web
browser can show.

## Start, or start again after cleaning up

Everything below is run from the root of this repository. Nothing has to be
installed on the host except Docker (and Git, to get the repository).

**1. Check that Docker is running.**

```bash
docker info > /dev/null && echo "Docker is running"
```

If this prints an error, start Docker Desktop and wait until it is ready.

**2. Get the repository**, if it is not on the machine any more, and go to
its root.

```bash
git clone https://github.com/KazmirFahrier/vda5050_bridge.git
cd vda5050_bridge
```

With an existing clone, `git pull` brings it up to date.

**3. Build the image.** Needed once, and again whenever the image has been
deleted. It downloads about 2.5 GB, takes 10 to 20 minutes and occupies
about 5 GB.

```bash
docker/sim.sh image
docker images vda5050-sim      # should list vda5050-sim:jazzy, about 5 GB
```

**4. Start the container.** The repository is mounted into it, so edits on
the host are seen inside at once.

```bash
docker/sim.sh up
```

**5. Build the workspace** inside the container: about half a minute on a
recent laptop. Needed after step 4 on a fresh machine, and again after
changing C++ code.

```bash
docker/sim.sh build
```

**6. Check that it works.** The quickest complete check is the fleet system
test, about three minutes. It ends with `PASS`.

```bash
docker/sim.sh fleet
```

**7. Run what you came for**, from the table below. For example, to watch a
robot and send it an order:

```bash
docker/sim.sh view      # leave it running; open the address it prints
docker/sim.sh order     # in a second terminal, after about two minutes
```

After a restart of the machine or of Docker, only step 4 is needed again
(and step 5 if the build volumes were deleted). Steps 3 to 5 are safe to
repeat: each does nothing if its work is already done.

## Commands

| Command | What runs |
|---|---|
| `docker/sim.sh test` | Unit tests and linters of all packages |
| `docker/sim.sh fleet` | The fleet manager, a broker and four simulated vehicles (the fleet system test) |
| `docker/sim.sh nav2` | The adapter driving real Nav2, robot simulated by Nav2's loopback simulator |
| `docker/sim.sh gazebo` | The same in Gazebo: lidar, AMCL, obstacles |
| `docker/sim.sh fleet-nav2` | The fleet manager driving two Nav2 robots in Gazebo through two adapters (no window; it prints what happens) |
| `docker/sim.sh view` | One robot: Nav2 and Gazebo with RViz on the browser desktop, to watch and click goals. Runs until stopped with Ctrl-C |
| `docker/sim.sh order` | While `view` runs: sends the robot a VDA 5050 order (A to C to D, between the pillars) |
| `docker/sim.sh shell` | A shell in the container |
| `docker/sim.sh down` | Stops and removes the container |

The desktop is at <http://localhost:6080/vnc.html?autoconnect=1&resize=scale>
once `view` has started it. `view` also starts a broker and the adapter and
tells AMCL where the robot stands, so after about two minutes the robot
accepts orders. `HEADLESS=False docker/sim.sh view` also opens the Gazebo
window.

## Stop, and clean up

| To | Run | Frees |
|---|---|---|
| Stop everything that is running | `docker/sim.sh down` | Memory and CPU; a few MB of disk |
| Delete the build results | `docker volume rm vda5050_build vda5050_install vda5050_log` | About 75 MB. Step 5 rebuilds them |
| Delete the image | `docker rmi vda5050-sim:jazzy` | About 5 GB. Step 3 rebuilds it |

Run them in this order: a volume or image that a container still uses
cannot be deleted. On macOS and Windows the space is freed inside Docker
Desktop's own disk file; the host gets it back when Docker compacts that
file.

To start again afterwards, begin at step 1 above.

## If something does not work

| What you see | What to do |
|---|---|
| `Cannot connect to the Docker daemon` | Docker is not running: step 1 |
| `No such container: vda5050_sim` | The container is not up: step 4 |
| `Unable to find image 'vda5050-sim:jazzy'` | The image is gone: step 3 |
| `Package 'vda5050_fleet' not found`, or a missing `install/setup.bash` | The workspace is not built: step 5 |
| The browser desktop shows nothing, or `view` ends at once | `docker/sim.sh down`, then steps 4 and 7 again |
| A test fails that passed before, right after another test | Left-over processes: `docker restart vda5050_sim`, then run it again |
| `port is already allocated` on `up` | Something else uses port 6080 or 8080: stop it, or remove the `-p` options in `docker/sim.sh` |

## Notes


- The source is the directory on the host, so edits there are seen inside at
  once. Build results live in Docker volumes (`vda5050_build`,
  `vda5050_install`, `vda5050_log`), not in the source directory.
- There is no GPU in the container. Gazebo renders the lidar and the windows
  in software, which is slow: expect the simulation to run below real time.
- The image is built for the host's architecture; ROS 2 Jazzy has packages for
  both x86-64 and arm64.

The fleet demo also runs without a container on macOS (`brew install cmake
ninja mosquitto`), see [vda5050_fleet/README.md](../vda5050_fleet/README.md).
