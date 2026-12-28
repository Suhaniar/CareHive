# Hospital Swarm Simulation

ROS 2 Jazzy + Gazebo Harmonic simulation of one hospital floor with three TurtleBot3 Waffle
delivery robots, each in its own namespace with a working LiDAR, all driven from one Xbox
controller (keyboard fallback). `robot_1` is the **master** (amber), `robot_2` and `robot_3` are
**slaves** (teal). The role is data (`robots.yaml` → `/robot_N/role`), not code.

One robot can map the floor with its LiDAR ([SLAM](#mapping-the-floor-slam)), and one robot can drive
itself to a named place ([navigation](#driving-to-a-named-place)).

## Status (2026-12-28)

| Part | State |
|---|---|
| Hospital world, 3 robots with LiDAR, roles | ✅ done |
| Xbox teleop | ✅ passes with simulated button presses; ⚠️ not yet checked with a real controller |
| Keyboard teleop | ✅ done |
| Map of the floor (SLAM, gaps filled) | ✅ done; walls on the west side are up to 20 cm off |
| One robot drives itself to a named place (Nav2 + our LQR) | ✅ 30 of 30 test drives arrived |
| Several robots navigating at once | next |
| Leader election, task allocation, mesh, infection-aware routes | not started (see `CLAUDE.md`) |

Quick start, once [installed](#install) and [built](#build):

```bash
source ~/capstone_ws/install/setup.bash
ros2 launch hospital_swarm_bringup sim.launch.py nav:=robot_1     # terminal 1
ros2 run hospital_swarm_navigation goto robot_1 PHARMACY          # terminal 2
```

## Floor layout (30 m × 20 m, origin at the centre, follows slide 13 of the deck)

```
 y=10 +-----------+----------------+--------------+------------+
      | Pharmacy  |    Ward A      | Isolation 1  | Isolation 2|   red floor = contaminated
      |           |  (6 beds)      +--------------+------------+
      |           |                |   Anteroom (orange, PPE)  |
y=1.7 +---D-------+--D-------------+----------D----------------+
      |              Main corridor, 3.4 m wide                  |
y=-1.7+--OPEN-----+------D-----+  T  +----------DOOR-----------+
      | Nurse     |    Lab     |     |   Charging bay          |
      | station   |            |     |   3 docks = spawn poses |
      |           |            |LIFT |                         |
y=-10 +-----------+------------+-----+-------------------------+
    x=-15       x=-5          x=3   x=6                      x=15
```

Walls are 2.5 m high and 0.15 m thick, with door openings (no doors). Every area has a coloured
floor and a name decal, and there are signs over the doors on the corridor side. Props are simple
primitives: beds, curtains, IV poles, wheelchairs, carts, shelving, benches, a fridge, lift
doors and chargers. The privacy curtains hang 0.3 m above the floor, so the LiDAR scan plane
passes under them. That's deliberate.

The world is **generated**: edit `src/hospital_swarm_gazebo/tools/generate_world.py`, then run
`python3 src/hospital_swarm_gazebo/tools/generate_world.py`. That rewrites
`worlds/hospital_floor.sdf`, the label textures and `worlds/hospital_floor_layout.yaml` (the 2-D
plan that RViz draws).

## Install

Ubuntu 24.04, ROS 2 Jazzy:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-joy ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-robot-state-publisher ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-msgs \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-tf2-tools ros-jazzy-tf2-ros \
  ros-jazzy-ros2launch ros-jazzy-launch-ros ros-jazzy-ros2cli-common-extensions xterm \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl ros-jazzy-nav2-planner \
  ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-lifecycle-manager
```

`ros-jazzy-ros-gz` brings Gazebo Harmonic (gz-sim 8) through the `gz_*_vendor` packages.
The robot model files come from `turtlebot3_gazebo`, which is used read-only.

## Build

```bash
cd ~/capstone_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose     # 68 tests: unit + flake8 + pep257
```

> **Rebuild after editing Python files.** The setuptools 84 in `~/.local` makes colcon *copy*
> the Python packages even with `--symlink-install`, so edits under `src/` don't reach
> `install/` until you run `colcon build` again.

## Run

```bash
# terminal 1: Gazebo + 3 robots + bridges + RViz
ros2 launch hospital_swarm_bringup sim.launch.py
#   options: headless:=true  rviz:=false  world:=hospital_floor  gz_verbosity:=2
#            robots_file:=/path/to/robots.yaml  gpu:=auto|nvidia|off
#            slam:=robot_1  (map the floor with that robot, see below)
#            nav:=robot_1   (that robot drives itself to named places, see below)

# terminal 2: Xbox controller
ros2 launch hospital_swarm_bringup teleop.launch.py
#   keyboard as well:  ros2 launch hospital_swarm_bringup teleop.launch.py robot:=robot_2 keyboard:=true
#   keyboard only:     ros2 launch hospital_swarm_bringup teleop.launch.py joy:=false keyboard:=true robot:=robot_3
```

Closing the Gazebo window stops the whole simulation.

### Adding a robot

Add one line to `src/hospital_swarm_bringup/config/robots.yaml`, then rebuild:

```yaml
  - {name: robot_4, x: 6.8, y: -8.6, yaw: 1.5708, role: slave}
```

The SDF, bridge, TF, RViz displays and joystick robot list all follow automatically. A robot can
also be added to a running sim with `spawn_robot.launch.py namespace:=robot_4 x:=... y:=...`.

## Mapping the floor (SLAM)

One robot builds a map from its LiDAR with [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)
while you drive it around:

```bash
# terminal 1: simulation + SLAM on robot_1 (any robot in robots.yaml works)
ros2 launch hospital_swarm_bringup sim.launch.py slam:=robot_1

# terminal 2: drive it. robot_1 is the robot the joystick and the keyboard start with
ros2 launch hospital_swarm_bringup teleop.launch.py
#   no controller:  ros2 launch hospital_swarm_bringup teleop.launch.py joy:=false keyboard:=true

# terminal 3: save the map when it is complete, BEFORE stopping terminal 1
ros2 run nav2_map_server map_saver_cli -f ~/capstone_ws/src/hospital_swarm_bringup/maps/my_map
```

RViz shows the map growing: white = free, black = wall or object, grey = not seen yet. The known
floor plan is switched off while mapping; tick **Floor plan** in the Displays panel to compare.

For a good map:

- Go into every room and pass within about 3 m of every wall. The LiDAR reaches only 3.5 m.
- Drive back through places you have already mapped. SLAM recognises them and removes the drift.
- The other robots are mapped as obstacles where they stand. For a map without them, copy
  `robots.yaml`, keep only the mapping robot, and add `robots_file:=/path/to/copy.yaml`.

`maps/hospital_floor.yaml` (with its `.pgm`, and a `.png` to look at) was made this way, with
`robot_1` alone on the floor and a script driving it about 290 m through every room. Floor that the
3.5 m LiDAR could not see was then filled in (see below):

![SLAM map of the hospital floor](src/hospital_swarm_bringup/maps/hospital_floor.png)

Checked against the simulation: the robot's position error during the drive was 9 cm on average and
20 cm at most. Walls are within 4 cells (20 cm) of their real place. The west side (pharmacy, nurse
station) is the least accurate.

`tools/fill_map_gaps.py` did the filling. It compares each unknown region with the collision shapes
in the world file and frees only open floor, never an occupied cell, furniture or the inside of a
wall. It does not correct drift. This map used `--classes FILL RESCAN --transform -0.052 0.033 -0.29`.

Gazebo's IMU has a perfect heading, a real one drifts. Replaying a drive with about 1° of drift per
20 minutes and 0.5 % wheel error gave 11 cm on average, 15 cm in the worst of 12 replays.

How it fits in:

- The map is in the hospital `map` frame, so it lines up with the Gazebo world and every robot can
  use it. While `robot_1` maps, its static `map → robot_1/odom` is replaced by
  `map → robot_1/odom_imu` (slam_toolbox: the drift correction) and `robot_1/odom_imu → robot_1/odom`
  (`imu_odometry`). The other robots don't change.
- `imu_odometry` takes the heading from `/robot_1/imu` instead of the wheels, as a real TurtleBot3
  does. The wheels are off by 6° after a drive through every room, and with a 3.5 m LiDAR that sees
  almost nothing in doorways and large rooms, SLAM cannot always repair that. `/robot_1/odom` itself
  stays wheel odometry.
- `config/slam.yaml` holds the tuning. The stock slam_toolbox values are made for LiDARs that see
  20 m and don't work here; the comments say what was changed and why.

## Driving to a named place

```bash
# terminal 1: simulation + navigation on robot_1
ros2 launch hospital_swarm_bringup sim.launch.py nav:=robot_1

# terminal 2: send it somewhere. Ctrl-C stops the robot
ros2 run hospital_swarm_navigation goto robot_1 ISOLATION 1
ros2 run hospital_swarm_navigation goto --list
```

For a shorter command, add this alias to `~/.bashrc`. Then `goto robot_1 ISOLATION 1` is enough:

```bash
alias goto='source ~/capstone_ws/install/setup.bash && ros2 run hospital_swarm_navigation goto'
```

Wait for `Managed nodes are active` in terminal 1 before the first goal. A new goal replaces the
current one. The names are the signs in the Gazebo world: `MAIN CORRIDOR`, `PHARMACY`, `WARD A`, `ANTEROOM`,
`ISOLATION 1`, `ISOLATION 2`, `NURSE STATION`, `LAB`, `LIFT` and `CHARGING BAY`. The exact spot in each
room is in `src/hospital_swarm_navigation/config/places.yaml`.

| Job | Done by |
|---|---|
| Where am I? | Nav2 `amcl`: LiDAR against `maps/hospital_floor`, on top of `imu_odometry` |
| Which way? | Nav2 `planner_server` (NavFn), with what the LiDAR sees added to the map |
| Follow the path | our LQR controller, `hospital_swarm_navigation/lqr.py` |
| Stop for obstacles | our `navigator` node |

**The planned path** is the cheapest route on a 5 cm grid (Dijkstra). Cells near walls, furniture and
anything the LiDAR sees cost more, so the path keeps its distance and goes through the middle of
doorways. Our code then smooths it. It is planned again only when something blocks the next 2 m or the
robot is more than 35 cm off the path.

**The LQR** steers on two errors, the distance from the path and the heading error, and adds the turn
rate that the path's own bend needs. Its gains are recomputed for the current speed. The weights
`q_lateral`, `q_heading` and `r_turn` are in `config/navigator.yaml`. The forward speed is not part of
the LQR: it is up to 0.22 m/s and drops in bends, near obstacles and before the goal. If the robot
faces the wrong way it turns on the spot first.

**Safety**: the robot slows down and stops for anything the LiDAR sees on its path, and plans a way
round it. It gives up after standing still for 30 s. Driving the robot by hand ends its goal. The
joystick's emergency stop ends it too and blocks new goals until it is released. The LiDAR sees only
one height (18 cm), so the robot does not notice things that are lower or higher.

### Test results

Measured on 2026-12-28: `robot_1` visited every place three times (30 drives), with robots 2 and 3
parked.

| | Result |
|---|---|
| Places reached | 30 of 30 |
| True distance from the goal (Gazebo) | 2-14 cm, but 16-22 cm in `PHARMACY` and `NURSE STATION` |
| Distance from the planned path, true position | 6.8 cm on average, 22 cm at most |
| Distance from the planned path, robot's own estimate | 1.0 cm on average, 6.3 cm at most |
| Smallest distance from the robot's centre to an object | 0.52 m |

The LQR follows the path closely. What is left is mostly localisation error, largest in the west,
where the map is least accurate.

| Safety test | Result |
|---|---|
| Box put on the path | planned a new path and arrived |
| No way out | gave up after 30 s |
| Goal cancelled / joystick e-stop | stopped in 0.16 s / 0.24 s; no new goals until the e-stop is released |
| Driven by hand during a goal | the goal ended and the joystick had control |

![Planned and actual paths of all drives](test_results/graphs/all_tours_xy.png)

![Distance from the planned path over time](test_results/graphs/all_tours_distance_vs_time.png)

The graphs show these 30 drives and one manual drive. The path figures cover the 27 with a planned
path. For drives 1-23 the plan was recomputed afterwards, because the recorder was not running yet;
in four of them it did not match the path taken, so those show only the actual path. Graphs, data and
logs are in `test_results/`.

### Recording your own drives

```bash
# with the simulation running and the workspace sourced; Ctrl-C to stop
python3 src/hospital_swarm_navigation/tools/record_paths.py robot_1
# draws the last drive and an overview into the same folder
python3 src/hospital_swarm_navigation/tools/plot_paths.py test_results/data/<date>_<time>
```

### Limits

Start the simulation with the robot on its dock: that is where localisation assumes it is. Only one
robot navigates at a time for now, and robots don't coordinate.

## Interfaces

Per robot `N`, namespace `/robot_N`:

| Topic | Type | Notes |
|---|---|---|
| `/robot_N/cmd_vel` | `geometry_msgs/TwistStamped` | `cmd_vel_stamped: true` in robots.yaml (matches the TB3 Jazzy bridge and Nav2 Jazzy) |
| `/robot_N/odom` | `nav_msgs/Odometry` | gz DiffDrive, `robot_N/odom` → `robot_N/base_footprint` |
| `/robot_N/scan` | `sensor_msgs/LaserScan` | gpu_lidar, 360 beams, 5 Hz, 0.12–3.5 m, frame `robot_N/base_scan` |
| `/robot_N/imu` | `sensor_msgs/Imu` | frame `robot_N/imu_link` |
| `/robot_N/joint_states` | `sensor_msgs/JointState` | wheel joints |
| `/robot_N/role` | `std_msgs/String` | `master` / `slave`, reliable + transient_local |
| `/robot_N/robot_description` | `std_msgs/String` | from robot_state_publisher |

Shared: `/clock` (bridged once), `/tf` and `/tf_static` (every frame prefixed `robot_N/`, static
`map → robot_N/odom` at the spawn pose), `/teleop/active_robot` (`std_msgs/String`, latched),
`/hospital/floor_plan` (`visualization_msgs/MarkerArray`, latched, for RViz). The `/swarm/*`
names are reserved for Phase 2.

With `nav:=robot_N`: `/map`, `/robot_N/navigate_to_pose` (`nav2_msgs/NavigateToPose` action),
`/robot_N/nav_path` (`nav_msgs/Path`, latched) and the topics of amcl and the planner.
`/teleop/estop` (`std_msgs/Bool`, latched) comes from the joystick node.

With `slam:=robot_N`: `/map` (`nav_msgs/OccupancyGrid`, latched), `/map_metadata`,
`/robot_N/pose` (`geometry_msgs/PoseWithCovarianceStamped`) and the `/robot_N/slam_toolbox/*`
services. Save the map with `map_saver_cli` as shown above: slam_toolbox's own `save_map` service
looks for the map in the robot's namespace and fails.

### GPU

Physics (DART) always runs on the CPU. The GPU renders the Gazebo GUI, RViz and the three
`gpu_lidar` sensors. `gpu:=auto` (the default) puts that rendering on the NVIDIA GPU:

- headless (`--headless-rendering`, EGL): pins the EGL vendor to NVIDIA, so Mesa is never tried;
- hybrid laptops whose display runs on the integrated GPU: turns on PRIME render offload for the
  GUI and RViz.

The launch log says which case applied (`GPU: NVIDIA ...`). To check, run `nvidia-smi`:
`gz sim server`, `gz sim gui` and `rviz2` appear in its process table as type `G` (the
`--query-compute-apps` list doesn't show graphics processes). `gpu:=nvidia` fails if there is no
NVIDIA driver; `gpu:=off` leaves the system default.

### Robot model: changes from the stock TB3 Waffle

The odometry has to match the robot's real motion (Nav2 depends on it in Phase 2), so
`model.sdf.template` differs from the stock model in two ways:

- **DiffDrive limits in every direction** (±0.26 m/s, ±1.82 rad/s, ±1.0 m/s², ±3.2 rad/s²). The
  stock model limits only forward acceleration, so braking and turn reversals were instant, the
  wheels skidded and odometry heading was 67° off after one fast left/right turn sequence.
- **Frictionless casters**, an ideal swivel caster. This had no measurable effect on drift.

The world floor has friction **μ = 2.0** (`FLOOR_MU` in `generate_world.py`). DART takes the
lower of the two surfaces' μ and the wheels are 1e5, so the floor sets the wheel grip. At μ = 1.0
the wheels still skidded in fast turns (6° heading error); at 2.0 odometry matches Gazebo ground
truth to 0.0 cm / 0.0° after the full joystick test run.

Gazebo's DiffDrive **keeps executing the last `cmd_vel` it received** (no timeout). If you
command a robot with `ros2 topic pub`, finish with a zero message. The joystick node always sends
zeros when it lets go of a robot, and when the teleop launch is stopped (Ctrl-C) it sends a final
zero to every robot.

## Xbox controller

Jazzy's `joy_node` uses the **SDL2 GameController** mapping (not the old ROS 1 / xpad one).
Everything below lives in `src/hospital_swarm_bringup/config/xbox.yaml`.

| Control | Index | Action |
|---|---|---|
| **LB** (hold) | button 9 | Deadman. Robots move only while it is held; releasing sends zero immediately |
| **RB** (hold with LB) | button 10 | Turbo: 0.26 m/s, 1.8 rad/s (normal mode: 0.13 m/s, 0.9 rad/s) |
| Left stick Y / X | axes 1 / 0 | Forward-back / turn (deadzone 0.1). Set `axis_angular: 2` for right stick X |
| **A / B / X** | buttons 0 / 1 / 2 | Select robot_1 (master) / robot_2 / robot_3 |
| **Y** | button 3 | "All robots" mode: the same command goes to every robot |
| D-pad left / right | buttons 13 / 14 | Cycle robot_1 → robot_2 → robot_3 → all → … |
| **Back / View** | button 4 | Emergency stop for all robots, latched |
| **Start / Menu** | button 6 | Release the e-stop (then release and press LB again before driving) |

The node also:
- sends one zero to any robot that loses control when the selection changes
- zeros every robot if `/joy` goes silent for more than 0.5 s (controller unplugged, joy_node died)
- publishes at 20 Hz only while LB is held, and when idle sends 3 zeros then goes quiet, so
  keyboard teleop or Nav2 can drive the other robots

**Verify the mapping once with your controller:** run `ros2 run joy joy_node` and
`ros2 topic echo /joy`, press each button, and fix any index in `xbox.yaml`. Pushing the left
stick forward must give a positive `axes[1]`, and pushing it left a positive `axes[0]`. Flip
`axis_linear_sign` / `axis_angular_sign` if not. Don't use the triggers as the deadman: they rest
at +1 until first pressed.

Controller setup:
- **USB** works out of the box (`xpad` kernel driver).
- **Bluetooth** Xbox controllers usually need [`xpadneo`](https://github.com/atar-axis/xpadneo).
- `joy_node` needs read access to `/dev/input/event*`: `sudo usermod -aG input $USER`, then log
  out and back in (or add a udev rule).
- **WSL2 / VMs** need USB passthrough (`usbipd` on Windows) before the controller is visible.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Grey robots / missing meshes in Gazebo | `turtlebot3_gazebo` not installed. The launch file adds `GZ_SIM_RESOURCE_PATH` itself, so don't set it in `.bashrc` |
| `/robot_N/scan` silent | The world must load the `Sensors` system (it does). Headless mode on a machine without a display needs EGL (`headless:=true` adds `--headless-rendering`) |
| `libEGL warning: egl: failed to create dri2 screen` (headless) | Mesa's EGL was tried first. `gpu:=auto` (default) pins EGL to NVIDIA, which removes it; harmless either way |
| Scans or GUI slow, `nvidia-smi` doesn't list `gz sim` | Launch with `gpu:=nvidia` and check the `GPU:` line in the log; check that `nvidia-smi` works at all |
| Robot drifts away from its odometry when turning | Floor μ too low or DiffDrive limits removed: see "Robot model" above |
| `XML Element[gz_frame_id] ... not defined in SDF` warnings | Harmless. The stock TB3 model gives the same warning, and the frame is applied (`robot_N/base_scan`) |
| Robot keeps driving after `ros2 topic pub` | Send a zero `cmd_vel` (DiffDrive has no timeout, see above) |
| `slam:=... needs slam_toolbox` | `sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server` |
| No `/map`, slam_toolbox drops every scan | `slam.launch.py` was started on its own. Use `sim.launch.py slam:=robot_1`, which also hands the robot's `map` transform over to SLAM |
| Map stays grey in the middle of a large room | Expected: no wall within the LiDAR's 3.5 m, so nothing comes back to measure |
| Joystick does nothing | Check that LB is held, `ros2 topic echo /joy` shows data, you're in the `input` group, and the e-stop is released (log says `EMERGENCY STOP`) |
| `[ERROR] [gazebo-1]: process has died [... exit code -2 ...]` after Ctrl-C | Normal: Gazebo's `gz sim` wrapper exits through the signal. Every other process stops cleanly. Closing the Gazebo window stops the whole sim without that line |
| Gazebo stays open after Ctrl-C | Happens often. `pkill -9 -f hospital_floor.sdf` |
| `goto`: `robot_1 has no navigator` | Start the simulation with `nav:=robot_1`, and check the name: `robot_1`, not `robot1` |
| `goto`: the robot is stuck | No free path for 30 s. Look at the LiDAR points and the green path in RViz, clear the way and send the goal again |
| The scan does not line up with the map while navigating | The robot was not on its dock at the start, or it was moved. Restart the simulation |
| `nav:=...` fails with `package 'nav2_...' not found` | Install the `ros-jazzy-nav2-*` packages listed under [Install](#install) |
| Two ROS installs (`~/ros2_jazzy` source build + `/opt/ros/jazzy`) | Works as long as `/opt/ros/jazzy` is sourced last. For a clean setup, source only `/opt/ros/jazzy` and this workspace |

## Phase 1 acceptance (measured on this laptop: RTX 5060 Laptop, 16 cores, 2026-12-21)

These are the first measurements, from before SLAM and navigation were added.

| Check | Result |
|---|---|
| `colcon build` clean, `colcon test` | ✅ no warnings from our packages; 26/26 tests (unit, flake8, pep257) |
| `sim.launch.py` starts, every area present | ✅ verified in the Gazebo GUI |
| 3 robots on the docks, robot_1 amber, 2–3 teal | ✅ Gazebo and RViz |
| `/robot_{1,2,3}/{cmd_vel,odom,scan,imu,joint_states,role}` + `/clock` | ✅ |
| `ros2 topic hz /robot_N/scan` | ✅ 4.99 / 5.01 / 5.01 Hz (headless, GPU EGL); scans see walls, chargers and the other robots |
| `ros2 topic pub /robot_2/cmd_vel` moves only robot_2 | ✅ robot_2 moved 1.10 m, the others 0.00 m |
| Joystick behaviour | ✅ with a virtual Xbox controller publishing `/joy` through the real `joy` → `swarm_teleop` → bridge chain: 32/32 checks. A/B/X select and D-pad cycle; LB deadman (stops 0.18 s after release; no idle `cmd_vel` spam); RB turbo 0.26 m/s / 1.80 rad/s (normal 0.13 / 0.90); Y drives all three together; Back e-stop latches until Start + LB re-press; `/joy` loss stops in 0.75 s; keyboard fallback drives a robot the joystick isn't using. Driven routes: robot_1 27.6 m and robot_2 17.2 m (turbo legs included), each within 12 cm of its waypoints, with no un-driven robot moving. ⚠️ **not yet checked with a physical Xbox controller** (none attached), and the SDL2 indices are unverified |
| `view_frames`: three prefixed trees under `map` | ✅ |
| Real-time factor, 3 robots | ✅ 1.00 headless; 1.00 with Gazebo GUI + RViz + teleop + test driver running (GPU 35 %) |
| Rendering on the GPU | ✅ `gz sim server`, `gz sim gui`, `rviz2` on the RTX 5060 (`nvidia-smi`), no Mesa/EGL warnings |
| Odometry vs Gazebo ground truth | ✅ 0.0 cm / 0.0° after the fast-turn tests; ≤ 10 cm / 0.3° after 17–28 m of driving with turbo legs (≈ 0.4 % of distance) |

## Packages

- `hospital_swarm_gazebo`: world, props, sign textures, robot SDF template, world generator.
- `hospital_swarm_bringup`: `sim`, `spawn_robot`, `teleop`, `slam` and `navigation` launch files,
  `robots.yaml`, `xbox.yaml`, `slam.yaml`, the map, RViz base config, `role_publisher`,
  `floor_plan_publisher`, `imu_odometry`, the launch-time generators (`fleet.py`, `robot_model.py`,
  `rviz_config.py`, `navigation.py`) and `tools/fill_map_gaps.py`.
- `hospital_swarm_navigation`: `navigator` (goal → path → LQR → `cmd_vel`), the `goto` command,
  `places.yaml`, `navigator.yaml` (LQR and safety), `nav2.yaml`, and the tools to record and plot
  paths. The LQR is ROS-free in `lqr.py` (unit-tested).
- `swarm_teleop`: `swarm_teleop_node`, with the ROS-free state machine in `teleop_core.py`
  (unit-tested).
