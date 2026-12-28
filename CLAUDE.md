# CLAUDE.md — Hospital Swarm Simulation (Phase 1 + navigation of one robot)

## What this project is

Capstone project: **Multi-Robot Swarm System for Hospital Delivery and Assistance** — a ROS 2
simulation of a swarm of delivery robots on a hospital floor, connected as one ROS 2 network over a
(simulated) mesh, with a **dynamic master–slave** coordination scheme.

The long-term design (from the project deck) has leader election, task allocation, pheromone
trails, infection-aware routing and a simulated mesh. **None of that is in scope yet.**

### Phase 1 scope (build ONLY this now)

1. A Gazebo world that looks and behaves like **one hospital floor** (layout below).
2. **3 TurtleBot3 robots** spawned in it, each in its own namespace, each with a working **LiDAR**
   (it must publish `/robot_N/scan`; SLAM uses the scan of the robot that is mapping).
3. **Manual remote operation ("ROV" / teleop) of all 3 robots from one Xbox controller**, with a
   keyboard fallback.
4. **robot_1 is the master, robot_2 and robot_3 are slaves.** For now the role is a static launch
   parameter, but it must be modelled as *data* (a parameter + a topic), never baked into names or
   code paths, because later the master is elected at runtime and can move to any robot.
5. **SLAM map from one robot's LiDAR** (added by the user on 2026-12-24): `slam:=robot_N` maps the
   floor with slam_toolbox while that robot is driven by hand.

6. **Navigation of one robot** (added by the user on 2026-12-28): `nav:=robot_N` + `goto robot_N
   ISOLATION 1`. Nav2 does localisation and planning, our own LQR node follows the path. Place names
   are exactly the signs in the Gazebo world.

Do not implement leader election, task allocation or mesh simulation in this phase.
Do structure the code so those can be added later without renaming topics or packages.

---

## Tech stack (pinned — do not change without asking)

| Item | Version / choice |
|---|---|
| OS | Ubuntu 24.04 (Noble) |
| ROS 2 | **Jazzy** (rclpy for all custom nodes) |
| Simulator | **Gazebo Harmonic** (`gz sim`, the version paired with Jazzy). NOT Gazebo Classic (`gazebo`/`gazebo_ros` packages do not exist on Jazzy). |
| ROS ↔ Gazebo | `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image` (apt: `ros-jazzy-ros-gz`) |
| Robot | **TurtleBot3 Waffle** (`TURTLEBOT3_MODEL=waffle`) — has the 360° LDS LiDAR and a wider base that suits a delivery robot. Burger is acceptable if Waffle causes problems; ask first. |
| Joystick | `joy` (`joy_node`, SDL2-based) + our own `swarm_teleop` node. Xbox One / Series controller, USB or Bluetooth. |
| Keyboard fallback | `teleop_twist_keyboard` |
| Viz | RViz2 |
| Navigation | `nav2_amcl` + `nav2_planner` (NavFn); path following is our own LQR in rclpy, not a Nav2 controller |
| SLAM | `slam_toolbox` (online async, lifecycle node), `nav2_map_server` only to save the map |

Install (verify each package exists for Jazzy before relying on it):

```bash
# As installed and verified 2026-12-21 (ros-jazzy-turtlebot3-gazebo IS on apt for Jazzy).
# xacro and teleop-twist-joy are not used: per-robot files come from string templates, and
# swarm_teleop replaces teleop_twist_joy.
sudo apt install ros-jazzy-ros-gz ros-jazzy-joy ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-robot-state-publisher ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-msgs \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-tf2-tools ros-jazzy-tf2-ros \
  ros-jazzy-ros2launch ros-jazzy-launch-ros ros-jazzy-ros2cli-common-extensions xterm \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl ros-jazzy-nav2-planner \
  ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-lifecycle-manager
```

Only copy model files (meshes, SDF) out of the TurtleBot3 packages. Do not edit installed packages.

---

## Workspace layout

Colcon workspace at `~/capstone_ws` (this repo):

```
capstone_ws/src/
  hospital_swarm_bringup/      # ament_python: top-level launch files, RViz config, robot list YAML
    launch/sim.launch.py       # world + all robots + bridges + RSP  (one command starts everything)
    launch/teleop.launch.py    # joy_node + swarm_teleop
    launch/spawn_robot.launch.py  # spawns ONE robot given namespace, pose, role  (reused per robot)
    launch/slam.launch.py      # slam_toolbox for one robot; started by sim.launch.py slam:=robot_N
    launch/navigation.launch.py  # amcl + planner + navigator; started by sim.launch.py nav:=robot_N
    config/robots.yaml         # list of robots: name, x, y, yaw, role  (single source of truth)
    config/xbox.yaml           # joystick mapping + speeds
    config/slam.yaml           # slam_toolbox tuning for the 3.5 m LiDAR (frames: slam.py)
    maps/hospital_floor.*      # map made with slam:=robot_1, gaps filled by tools/fill_map_gaps.py
    rviz/swarm.rviz
  hospital_swarm_gazebo/       # ament_cmake: world + models only
    tools/generate_world.py    # GENERATES worlds/hospital_floor.sdf, *_layout.yaml, sign textures
    worlds/hospital_floor.sdf
    models/...                 # beds, carts, desks, door frames, charging dock, signs
    models/turtlebot3_waffle_swarm/model.sdf.template  # TB3 Waffle, @NS@ placeholders
  hospital_swarm_navigation/   # ament_python: lqr.py (ROS-free), navigator node, goto command
    config/places.yaml         # named goals; names = signs in the world
    config/navigator.yaml      # LQR weights, speeds, safety distances
    config/nav2.yaml           # amcl + planner template (@NS@ etc., filled by bringup navigation.py)
  swarm_teleop/                # ament_python: the multi-robot joystick node
    swarm_teleop/swarm_teleop_node.py
    swarm_teleop/teleop_core.py     # ROS-free state machine (unit-tested)
  swarm_msgs/                  # (create EMPTY placeholder only if needed; real msgs come in Phase 2)
```

Adding a 4th robot later must mean **adding one line to `robots.yaml`**, nothing else.

---

## Namespaces, topics and frames (follow exactly — later phases depend on this)

Per robot `N ∈ {1,2,3}`, namespace `/robot_N`:

| Topic | Type | Notes |
|---|---|---|
| `/robot_N/cmd_vel` | `geometry_msgs/TwistStamped` | Chosen: the TB3 Jazzy bridge uses TwistStamped; `cmd_vel_stamped: true` in robots.yaml |
| `/robot_N/odom` | `nav_msgs/Odometry` | from gz DiffDrive |
| `/robot_N/scan` | `sensor_msgs/LaserScan` | from gz gpu_lidar, frame `robot_N/base_scan` |
| `/robot_N/imu` | `sensor_msgs/Imu` | |
| `/robot_N/joint_states` | `sensor_msgs/JointState` | |
| `/robot_N/role` | `std_msgs/String` (`"master"`/`"slave"`), reliable + transient_local | Static for now; later replaced by `/swarm/leader` |

Shared:
- `/clock` — bridged once, every node uses `use_sim_time:=true`.
- `/tf`, `/tf_static` — **global**, with every robot frame prefixed `robot_N/` (`robot_N/odom`,
  `robot_N/base_footprint`, `robot_N/base_link`, `robot_N/base_scan`, ...). Use
  `robot_state_publisher`'s `frame_prefix` and set the DiffDrive plugin's `frame_id` /
  `child_frame_id` and the lidar `gz_frame_id` to the prefixed names. This lets one RViz show all
  three robots. A static `map → robot_N/odom` transform at each spawn pose is fine for Phase 1.
- `/teleop/active_robot` — `std_msgs/String`, which robot the joystick currently drives.
- `/hospital/floor_plan` — `visualization_msgs/MarkerArray`, latched; 2-D plan for RViz from
  `worlds/hospital_floor_layout.yaml` (generated with the world).
- `/map` — `nav_msgs/OccupancyGrid`, latched, only with `slam:=robot_N`. That robot's static
  `map → robot_N/odom` is replaced by `map → robot_N/odom_imu` (slam_toolbox) `→ robot_N/odom`
  (`imu_odometry`: spawn pose + IMU heading correction), so the map is in hospital coordinates.
- `/teleop/estop` — `std_msgs/Bool`, latched; the navigator refuses goals while it is true.
- `/robot_N/navigate_to_pose` — `nav2_msgs/NavigateToPose` action, and `/robot_N/nav_path`
  (`nav_msgs/Path`), only with `nav:=robot_N`. TF is as with `slam:=`, with amcl for slam_toolbox.
- Reserve (do not create yet) the `/swarm/*` topics from the design: `heartbeat`, `leader`,
  `tasks`, `assign`, `pheromone`, `status`. Do not use any `/swarm/...` name for something else.

### Multi-robot gotchas you must handle
- Each spawned TB3 needs **unique Gazebo topic names** for its DiffDrive, JointStatePublisher, IMU
  and LiDAR plugins (e.g. `/model/robot_1/cmd_vel`, `/robot_1/scan`). The stock TB3 `model.sdf`
  hard-codes them, so generate the SDF per robot at launch time from a template (string replace or
  xacro) and spawn with `ros_gz_sim create -string ... -name robot_N -x -y -Y`.
- Run one `ros_gz_bridge parameter_bridge` per robot with a generated YAML config (or one bridge
  with all entries). Bridge `/clock` exactly once.
- **cmd_vel type:** on Jazzy some stacks (Nav2, newer TB3 packages) moved to `TwistStamped`. Check
  what the gz DiffDrive bridge entry and the TB3 Jazzy launch files use, pick ONE type for
  `/robot_N/cmd_vel`, write it in `config/robots.yaml` as `cmd_vel_stamped: true|false`, and make the
  teleop node honour it. Prefer `TwistStamped` if the TB3 Jazzy bridge already uses it (Nav2 Jazzy
  defaults to stamped, which will matter in Phase 2).
- Set `GZ_SIM_RESOURCE_PATH` in the launch file (via `AppendEnvironmentVariable`) so the world's
  `model://` URIs and TB3 meshes resolve. Never rely on the user's `.bashrc` for it.
- Gazebo must be headless-capable: `sim.launch.py` takes `headless:=true` (server only, `-s`).

---

## The world: `hospital_floor.sdf`

Match the hospital floor from the deck (slide 12). Roughly 30 m × 20 m, one floor, built mostly
from SDF primitives (boxes/cylinders with simple materials) so it loads offline and fast. Gazebo
Fuel models are allowed only if they are cached/downloaded by the launch or documented in README,
and only for props (never for the walls).

Required areas (label each with a flat coloured floor patch and/or a text/sign box so they are
recognisable from the top view):

| Area | Contents | Notes for later phases |
|---|---|---|
| **Main corridor** | ≥ 2.5 m wide spine joining everything; a T or L junction | Robots must be able to pass each other |
| **Nurse station** | Counter/desk near the centre | Task source in Phase 2 |
| **Ward A** | 4–6 beds, bedside tables, curtains as thin boxes, door opening ≥ 1.2 m | Clean zone |
| **Isolation zone** | 2 rooms behind an anteroom, red/orange floor tint, door openings | Contaminated zone; deliberately at the far end so it is a "dead zone" for the mesh later |
| **Pharmacy** | Shelving + counter, door opening | Pickup point |
| **Lab** | Benches, sample fridge (box) | Pickup/drop point |
| **Charging bay** | 3 marked docks (small raised pads or coloured squares) | **Robots spawn here**, one per dock |
| **Lift lobby** | Small alcove with a lift door shape | Another comms dead zone later |

Other requirements:
- Static obstacles that make the LiDAR scan interesting: wheelchairs/carts/IV poles as simple
  shapes in rooms and one or two along corridor walls (not blocking the corridor).
- Walls 2.5 m high, 0.15 m thick, all `<static>true</static>`, with proper `<collision>` so the LiDAR
  sees them. Door openings, not door models (no moving doors in Phase 1).
- Floor with friction suitable for TB3 (don't let robots slide).
- Ambient + directional light; physics step 0.001–0.004 s with real-time factor near 1 on a laptop.
- Include the required Harmonic system plugins in the world: `Physics`, `UserCommands`,
  `SceneBroadcaster`, `Sensors` (with `ogre2` render engine) and `Imu` — the LiDAR will not publish
  without the Sensors system.
- Spawn poses (charging bay) go in `config/robots.yaml`, not in the world file.

Make the **master visually distinct**: tint robot_1's top plate (or add a small coloured beacon
cylinder) amber, slaves teal — the same colours the deck uses. Colour comes from the `role` field in
`robots.yaml` so it can be changed without code edits.

---

## Teleop: one Xbox controller drives all three robots

Write a custom rclpy node `swarm_teleop_node` (do not just launch three `teleop_twist_joy`
instances; they would all respond to the stick at once). It subscribes to `/joy` and publishes to
the selected robot's `cmd_vel`.

### Required behaviour
- **Deadman:** robots move only while **LB** is held. Release → publish zero velocity immediately.
- **Turbo:** hold **RB** (with LB) for the higher speed limits.
- **Left stick Y** → linear x, **left stick X** (or right stick X, configurable) → angular z.
  Apply a deadzone (~0.1) and scale to TB3 Waffle limits (max ≈ 0.26 m/s linear, ≈ 1.8 rad/s
  angular; normal mode about half of that).
- **Robot selection:** **A = robot_1 (master)**, **B = robot_2**, **X = robot_3**,
  D-pad left/right = cycle. **Y = "all robots"** mode (same command to every robot; useful for
  formation tests).
- On every selection change, send one zero `cmd_vel` to the robot(s) that just lost control.
- **Back/View = emergency stop all**: zero to every robot, latch until **Start/Menu** is pressed.
- **Watchdog:** if `/joy` messages stop for > 0.5 s, send zero to every robot.
- Publish at a fixed rate (20 Hz) while LB is held; do not spam zeros when idle (send a few, then stop),
  so a keyboard teleop or, later, Nav2 can command a robot that the joystick is not driving.
- Publish `/teleop/active_robot` and log the selection change once (`INFO`).
- The robot list comes from `robots.yaml`, not hard-coded, so the node works for any N.

### Mapping must be config, not code
`config/xbox.yaml` holds every axis/button index, the deadzone, the speeds and the stamped flag.
The ROS 2 Jazzy `joy_node` uses **SDL2 game controller** mapping, which is *different* from the old
ROS 1 / `xpad` jsX mapping. Expected SDL2 indices (used in xbox.yaml; NOT yet verified on a physical controller):

```
buttons: A=0 B=1 X=2 Y=3 BACK=4 GUIDE=5 START=6 LSTICK=7 RSTICK=8 LB=9 RB=10
         DPAD_UP=11 DPAD_DOWN=12 DPAD_LEFT=13 DPAD_RIGHT=14
axes:    LX=0 LY=1 RX=2 RY=3 LT=4 RT=5
```

Before finalising, **ask the user to run `ros2 run joy joy_node` + `ros2 topic echo /joy` and press
each button** (or check the actual indices yourself if a controller is attached), then fix the YAML.
Check the sign of the stick axes (push forward must drive forward). Do not use the triggers as the
deadman (they rest at a non-zero value until first pressed).

### Keyboard fallback
`teleop.launch.py robot:=robot_2 keyboard:=true` starts `teleop_twist_keyboard` in a new terminal
(`prefix: xterm -e`), remapped to `/robot_2/cmd_vel` (with the `stamped` parameter matching
`robots.yaml`).

### Controller setup notes to put in README
- USB works out of the box (`xpad`). Bluetooth Xbox controllers usually need `xpadneo`.
- `joy_node` needs read access to `/dev/input/event*` (user in `input` group, or run once with the
  right udev rule).
- WSL2 / VMs need USB passthrough (`usbipd`) for the controller; mention this, don't try to automate it.

---

## Launch interface (what "done" looks like for the user)

```bash
cd ~/swarm_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch hospital_swarm_bringup sim.launch.py            # Gazebo + 3 robots + bridges + RViz
ros2 launch hospital_swarm_bringup teleop.launch.py         # Xbox control
# options: sim.launch.py headless:=true rviz:=false world:=hospital_floor slam:=robot_1
```

RViz config shows: all three robot models, their LiDAR scans in three colours, odometry trails,
and the TF tree; fixed frame `map`.

---

## Acceptance checklist (verify every item before saying Phase 1 is done)

- [ ] `colcon build` is clean, no warnings from our packages; `colcon test` / flake8 pass for Python.
- [ ] `sim.launch.py` starts with no errors; Gazebo shows the hospital floor with every area above.
- [ ] 3 robots spawn on the charging docks; robot_1 is amber (master), robots 2–3 teal.
- [ ] `ros2 topic list` shows `/robot_{1,2,3}/{cmd_vel,odom,scan,imu,joint_states,role}` and `/clock`.
- [ ] `ros2 topic hz /robot_N/scan` ≈ 5 Hz for each robot; scans see walls in RViz.
- [ ] `ros2 topic pub` on `/robot_2/cmd_vel` moves only robot_2.
- [ ] Joystick: A/B/X select robots, LB deadman works, RB turbo works, Y drives all three,
      Back stops all, unplugging the controller stops all within 0.5 s.
- [ ] `ros2 run tf2_tools view_frames` shows three separate prefixed trees under `map`.
- [ ] Real-time factor ≥ 0.7 with 3 robots on a normal laptop (state the measured value).
- [ ] README.md documents install, build, launch, controller mapping and troubleshooting.

If something can't be verified here (e.g. no controller or no GPU attached), say which items are
unverified instead of ticking them.

---

## Working rules for Claude Code

- Python (rclpy) for all nodes; launch files in Python. Type hints, small functions, parameters
  declared with defaults and descriptions. No hard-coded robot counts or names outside `robots.yaml`.
- Every node and launch file uses `use_sim_time:=true` in simulation.
- Before writing a bridge entry or plugin config, check the real Harmonic message/plugin names
  (`gz topic -l`, `gz topic -i -t <topic>`, `ros2 interface show`) instead of guessing.
- If an apt package or a TurtleBot3 Jazzy file differs from what this doc says, trust what's
  installed, update this doc's relevant line, and tell the user.
- Keep commits small and focused (world, spawning, bridge, teleop, RViz, README).
- Ask before: changing ROS/Gazebo versions, switching robot model, adding heavy dependencies,
  or starting anything from "Later phases".

---

## Later phases (context only — do NOT build now)

So today's choices don't block these:
1. **Navigation for every robot at once** (one robot works, see Phase 1 scope) in `/robot_N` (needs the namespaced cmd_vel/odom/scan + prefixed TF above).
2. **swarm_msgs** + `/swarm/heartbeat` (2 Hz, best-effort), `/swarm/leader`, `/swarm/tasks`,
   `/swarm/assign` (reliable, transient-local), `/swarm/pheromone`, `/swarm/status`.
3. **Dynamic master election** (Bully-style, term numbers, score = w1·battery + w2·mesh neighbours +
   w3·(1 − load)); `/robot_N/role` then becomes derived from `/swarm/leader`, and the amber
   colour should follow the elected master.
4. **comm_sim** relay node that forwards `/swarm/*` only between robots within radio range (walls
   block links), simulating a mesh with dead zones in the isolation zone and lift lobby.
5. Infection-aware routing (clean vs contaminated routes), emergency priority, battery/fault
   handling, and the fixed-master / single-AP baseline for evaluation.
