# Start VRX, Nav2, waypoints and the viewers

## PWM command output

The thruster adapter publishes `std_msgs/msg/Float64` pulse widths in microseconds
on `/wamv/thrusters/left/pwm` and `/wamv/thrusters/right/pwm` at its 20 Hz control
rate. This rate is the ROS command update rate. An ESC driver generates the
electrical pulses at the frequency required by the hardware.

Defaults are 1100 us reverse, 1500 us neutral and 1900 us forward. Configure the
adapter's `pwm_min_us`, `pwm_neutral_us` and `pwm_max_us` parameters at startup.
Stops, disarming and watchdog faults publish neutral on both PWM topics.
`/nav/safety_status` includes `left_pwm_us` and `right_pwm_us`.

The controller's actuator output consists only of the two PWM topics. The
separate `pwm_simulator` node consumes them and drives Gazebo's force interface.
It starts with the interfaces launch file. Set `simulate_pwm:=false` to disable
this Gazebo driver when using a hardware PWM driver. If changing PWM limits,
configure the same limits on both nodes.

The linear simulation mapping associates -100 N with minimum PWM, 0 N with
neutral and 180 N with maximum PWM. These defaults are simulation assumptions. A
physical deployment requires the ESC's pulse limits and measured thruster
calibration, plus a hardware driver that returns to neutral on command loss.

For a terminal-by-terminal demonstration with waypoint missions and reproducible
obstacle spawn commands, use [DEMO_README.md](demo/DEMO_README.md).

These instructions start from **no running simulation processes**. Use a separate
Ubuntu/WSL terminal for each numbered section. Every block includes its own
working directory and environment setup.

Navigation uses **GNSS + IMU localization only**, using the installed Jazzy
`robot_localization` extended Kalman filter. GPS supplies position; IMU supplies
orientation and angular velocity; the filter estimates linear velocity from
successive positions. LiDAR still supplies obstacles. Accelerometer readings are
not double-integrated into position. See [localization details](results/LOCALIZATION.md).
This remains a simulation development baseline, not a physical-boat controller.
The ground-truth launch mode and console entry point have been removed. No boat
model/world pose topic is bridged or consumed, including by the click interface.
See [the sensor-only audit](results/SENSOR_ONLY.md).

After updating the code, rebuild once with all simulations stopped:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
cd nav2_ws
colcon build --base-paths src --symlink-install
```

Recommended startup order: **Terminal 1 → Terminal 4 → Terminal 5 → Terminal 2**.
Leave Terminal 3 (Pygame) closed unless you need it. Let both GUI windows finish
loading, then wait about five seconds before arming in Terminal 2.

The current navigation profile renders the three cameras at 2 Hz instead of
30 Hz. LiDAR remains at 10 Hz. A measured comparison improved headless progress
from about 0.51× to 1.00× real time; the combined Intel Gazebo + NVIDIA RViz test
ran at about 0.96×. These are bounded tests on this laptop, not a universal rate
guarantee. See [the performance diagnosis and results](results/PERFORMANCE.md).

## Click a destination directly in Gazebo

The **Boat navigation** panel sends water-surface clicks to Nav2. It uses the
same planner, LiDAR costmaps and guarded thruster adapter as the waypoint client.
The boat travels to a fixed clicked destination; it does not continuously follow
the mouse. Click again to cancel the old goal and request a new destination.

Build the ROS package after pulling these changes. From the repository root,
source ROS and VRX, then run `colcon build --symlink-install --packages-select vrx_nav2`.
If using the nested workspace build described above, build there instead.
Start `navigation.launch.py` as usual (Terminal 1); it now includes the
`click_goal` bridge. For a simulation that was already running before the update,
source its install environment and run this in a separate terminal:
 
```bash
ros2 run vrx_nav2 click_goal --ros-args -p use_sim_time:=true
```

Open the new viewer **instead of Terminal 4's viewer**:

```bash
# From the repository root, in Ubuntu/WSL:
bash nav2_ws/click_viewer.sh
```

The script compiles the Gazebo GUI plugin using the installed Gazebo 8 / Qt 5
development libraries. If development packages are missing, install
`ros-jazzy-gz-gui-vendor`, `ros-jazzy-gz-rendering-vendor`,
`ros-jazzy-gz-transport-vendor`, `qtdeclarative5-dev`, `cmake` and `g++`.
The viewer uses the simpler Ogre renderer on Intel; the sky effect is omitted.
The existing server retains its original rendering and sensor configuration.

1. Enable **Click to navigate** in the Boat navigation panel.
2. Left-click water near the boat. Dragging still moves the camera.
3. Read the destination and navigation result in the panel.
4. Press **Stop boat** to request cancellation and disarm thrust.

Each new destination requests arming through `/nav/arm`; stale sensors or other
arming faults are reported in the panel. Arrival and navigation failure disarm
the boat. Do not send waypoint or RViz goals at the same time as GUI goals.
Keep the bridge terminal running if it was started separately.

Clicks are camera-ray intersections with mean water level `z=0`. The bridge
uses `/nav/localization/world_to_map`, calculated from the first GNSS fix,
IMU heading, antenna mounting offset and Sydney's fixed WGS84 geographic reference.
It never reads Gazebo boat pose. The bridge rejects a missing datum, stale
boat pose, and destinations outside the static map or on occupied/unknown cells.
Nav2 checks its LiDAR obstacle
costmaps during planning and control; a blocked destination may fail instead of
being reachable. Waves, camera projection and the 0.8 m goal tolerance mean
arrival is approximate. This tool is for this simulated Sydney world only.
The bridge relies on the current identity `map -> odom` convention. Sydney uses
ENU world axes and heading zero; changing the world georeference requires updating
the `world_latitude`, `world_longitude`, `world_altitude` localization parameters.

Validation: the automated coordinate/navigation suite is under `src/vrx_nav2/test`.
`test/click_goal_probe.py` is an explicit live smoke test that moves the boat
four metres, checks arrival, and tests cancellation/disarming.

## Terminal 1 — simulation and Nav2

Paste:

```bash
cd ~/mtr-lidar-starter
bash nav2_ws/run.sh
```

Leave this terminal running. It starts **one headless Sydney Regatta simulation**,
the LiDAR and simulation-clock bridges, GPS/IMU localization/TF, Nav2 and the guarded
thruster adapter. No separate LiDAR bridge is needed.

Wait for:

```text
Managed nodes are active
```

The boat starts disarmed. The Gazebo window is opened separately in Terminal 4.
The launch uses a temporary navigation model; it does not edit the installed VRX
source. All sensors remain present, and the LiDAR configuration is unchanged.
If you need the original 30 Hz camera feeds, start with
`bash nav2_ws/run.sh camera_rate:=30.0`; expect higher rendering load.
Do not also launch `competition.launch.py` or another simulator.

The first accepted GPS fix and IMU heading define the local origin: +X is the
initial forward heading and +Y is left. Start this mode with a fresh, stationary
simulation. Restarting localization alone while the boat has moved would redefine
the waypoint frame. There is no AMCL initial-pose step. A stale GPS or IMU stops
the navigation pose feed and the thrust watchdog disarms the boat; fresh EKF
prediction messages cannot bypass this check.

Only `localization:=gps_imu` is accepted; there is no ground-truth fallback.
The previous implementation is archived under `nav2_ws/diagnostics/` for reference
and is not installed as a navigation executable. Existing obstacle coordinates assume the normal
fresh spawn; they are approximate relative to the measured GPS/IMU datum.

## Terminal 2 — arm and send waypoints

When Terminal 1 is ready, paste:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: true}'
```

Check that the response says `success=True` and `message='armed'`. Arming now
requires three fresh clouds and one second of stable inputs. If it reports
`waiting for three fresh clouds` or stale pose/LiDAR, wait for the inputs and
retry once after the windows have finished loading; do not bypass the gate or
keep re-arming repeatedly if a fault returns.

For a first goal four metres forward, paste:

```bash
ros2 run vrx_nav2 waypoints '[[4,0,0]]'
```

After that completes, try two more waypoints:

```bash
ros2 run vrx_nav2 waypoints '[[7,0,0],[10,1,0]]'
```

Alternatively, immediately after a fresh simulation start, use this short
two-waypoint sequence (previously tested with ground truth; GPS/IMU test scope is
listed in [LOCALIZATION.md](results/LOCALIZATION.md)):

```bash
ros2 run vrx_nav2 waypoints '[[4,0,0],[7,0,0]]'
```

Run one waypoint command at a time. Each triple is `[x, y, yaw]`, in **metres and
radians**, relative to the local map origin measured at localization startup.
+X is its initial forward direction; +Y is left. Coordinates are absolute in this
local map, not relative to the boat's current position. Start with forward goals.

`status=4`, `error_code=0` means the navigation action succeeded. For multiple
waypoints, also check `missed_waypoints=[]`. The configured position tolerance is
0.8 m. The boat can coast after thrust reaches zero.

**Driving to the origin is not a simulation reset.** `[4,0,0]` requests x=4 m,
y=0 m, yaw=0 rad. `[0,0,4]` requests the origin with yaw=4 rad (about 229 degrees),
which can require a wide curved approach with this forward-only boat. To obtain
the original boat pose, zero motion, and a clean obstacle/costmap scene, use the
stop/restart procedure instead of navigating back.

The November 9 arrival fix uses a 0.25 m/s cruise limit, a shorter 1.25–2.5 m
velocity-scaled lookahead, earlier path-based approach scaling, and no tracking
point extrapolation past the goal. Position tolerance (0.8 m) and heading tolerance
(0.7 rad) are unchanged. One live retest reached `(4,0,0)` successfully after the
old profile repeatedly missed the goal. See [arrival tests](results/ARRIVAL.md).


To inspect the safety gate in this terminal when no waypoint client is running:

```bash
ros2 topic echo /nav/safety_status
```

Ctrl+C stops that status display. A sensor fault disarms the adapter; once the
fault is resolved, explicitly arm again before sending another goal.

## Terminal 3 — optional Pygame costmap viewer (normally leave closed)

Paste:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
source install/local_setup.bash
ros2 run mtr_lidar_starter costmap_viewer --ros-args -p use_sim_time:=true
```

This opens your existing Pygame viewer and uses the live `/lidar/points` stream.
It does **not** replay a recording. Leave the window open while navigating.

The Pygame grid is your original custom sensor-frame costmap: red is obstacle
returns, green is ray-observed space, and gray is unknown. It is **separate from
Nav2's costmaps**, which are displayed in RViz. Its height filtering also differs
from the Nav2 filter. Press Escape or close the Pygame window to stop this viewer.

Do not use the starter's top-level `run.sh` here: that workflow plays a bag by
default, which would introduce recorded points and another simulation clock.

## Terminal 4 — Gazebo simulation window

Paste:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
env -u LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER=d3d12 \
  MESA_D3D12_DEFAULT_ADAPTER_NAME=Intel gz sim -g
```

`-g` opens **only the GUI** and attaches to the simulator already running in
Terminal 1. It does not start another physics server. You can watch the boat move
while Nav2 and the other viewers run.

This selects **Intel acceleration only for the GUI**. Terminal 1 retains NVIDIA
for the simulation's GPU LiDAR; Terminal 5 uses NVIDIA for RViz. Ogre2 and the
sensors are unchanged. Pygame is optional and can be left closed.

The NVIDIA GUI command crashed on this laptop. The llvmpipe software fallback
used about four CPU cores and sensor delays triggered a safety stop. The separate
Intel GUI is the tested choice for this navigation profile. After the processing
and camera-rate fixes, the combined-viewer test ran at about 0.96× real time,
with a maximum observed filtered-cloud gap of 0.62 seconds, and completed the
(4,0) and (7,0) waypoint mission. Long-term driver stability is not established.
Avoid opening/restarting the GUI during a mission: initialize both viewers
before arming. If a fault returns, keep the warning details and diagnose it
rather than repeatedly re-arming.

## Terminal 5 — RViz with Nav2 costmaps

Paste:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  rviz2 -d nav2_ws/src/vrx_nav2/config/navigation.rviz \
  --ros-args -p use_sim_time:=true
```

The supplied configuration uses `map` as the fixed frame and includes:

- WAM-V model and TF axes.
- Filtered LiDAR from `/nav/points`.
- Bounded-water map prior.
- Global and local Nav2 costmaps.
- Global path, controller path, lookahead point and boat footprint.

The boat must be armed from Terminal 2 before moving. Use the Nav2 goal tool in
RViz to select a position and forward heading, or use the waypoint commands in
Terminal 2. Do not send both at once. No AMCL initial-pose step is needed for this
GPS/IMU baseline.

## Stop everything

First cancel an active waypoint client with Ctrl+C in Terminal 2. Then disarm:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
ros2 service call /nav/arm std_srvs/srv/SetBool '{data: false}'
```

Close Pygame, Gazebo GUI and RViz, or Ctrl+C their respective terminals.
Finally, Ctrl+C **Terminal 1** and allow several seconds for the wrapper to stop
Nav2 and its Gazebo process group. Start the next session from Terminal 1 again.

## Rebuild only after changing package files

With the simulation stopped:

```bash
cd ~/mtr-lidar-starter
source nav2_ws/env.sh
cd nav2_ws
colcon build --base-paths src --symlink-install
```

You do not need to rebuild each time you start the simulation. The warning about
`.deps/root/opt/ros/jazzy` lacking `local_setup.*` files is expected for our locally
extracted Nav2 dependencies. A successful build ends with `1 package finished`.

## Understanding slow motion and stops

### Clock jumps and disconnected TF trees

On November 11, five Sydney servers were found publishing the same Gazebo world
clock. One ROS bridge forwarded these competing clocks, repeatedly clearing TF
and disconnecting `map` from `nav_base`. Counting ROS `/clock` publishers alone
missed the source: check both sides while the problem is present:

```bash
ros2 topic info /clock --verbose
gz topic -i -t /world/sydney_regatta/clock
```

Expect one clock publisher on each side. Start Terminal 1 with
`bash nav2_ws/run.sh` so the session supervisor owns cleanup. It now refuses
overlapping sessions and pre-existing Sydney servers in the same Gazebo
partition, and handles SIGTERM/SIGHUP (including terminal closure) with descendant
cleanup. Direct `ros2 launch` commands bypass this supervisor. Avoid Gazebo Reset
while Nav2 is active; stop and restart the entire session instead.

After competing clocks or a reset, disarm and restart Terminal 1 plus the viewers.
Do not re-arm the old localization instance: stored timestamps and datum may
belong to a different simulation run. If startup reports an existing server,
stop its owning launch first. Inspect `ps -C ruby -o pid,ppid,args` for leftovers;
identify the Sydney **server** before stopping it, rather than killing every
Gazebo/ROS process or a GUI viewer.

The default navigation map is now **200 × 200 m**, covering local x/y from
`-100` to `100` m, rather than the original x `[-10,40]`, y `[-20,20]` course.
RViz displays the map; its window and decorative grid do not limit movement.
The map's occupied outer border and boat-clearance costs still limit navigation
near ±100 m. This expands the old boundary; it does not provide unlimited travel.
LiDAR, footprint, inflation and sensor watchdog settings are unchanged. Free map
cells are an assumed water prior, not proof of clear water or a surveyed shoreline.

Rebuild and restart Terminal 1 to load the new map; an already-running map server
keeps its old map. Start the clickable Gazebo viewer and RViz as usual. A goal
such as `[45,0,0]` is now inside the map, but actual reachability still depends on
obstacles and boat motion. At 1.0 m/s, a 45 m trip takes at least 45 seconds,
plus acceleration, turning and approach time.

To restore the original small course for a wall-spanning demo, use:

```bash
cd ~/mtr-lidar-starter
bash nav2_ws/run.sh map:="$PWD/nav2_ws/src/vrx_nav2/config/water.yaml"
```

The same `map:=/absolute/path/to/map.yaml` option accepts another prepared map.

Nav2 requests up to **1.0 m/s** on clear stretches and slows earlier for turns
and the final approach. The thrust adapter caps the speed command at 1.0 m/s.
Gazebo clicks complete within 0.8 m of the destination at any heading.
Click routes use the Smac 2D planner and allow the boat to pivot toward the
route. The planner reserves space for the hull to turn, and the thrust adapter
checks LiDAR returns along the pivot.

The merged upstream profile uses an 8 m approach slowdown, 0.05 m/s minimum approach
speed, acceleration limits, obstacle speed regulation and sensor watchdogs.
Short goals may spend most of their time approaching and remain slower than
cruise speed. Rebuild and restart Terminal 1 to apply it. The faster profile has
passed the automated checks and a short headless click/stop test; long-distance goal overshoot and obstacle clearance at
this speed still require live validation. Restore `desired_linear_vel: 0.25` in
`src/vrx_nav2/config/nav2.yaml` within this workspace for the previous profile.

Read the gate from Terminal 2:

```bash
ros2 topic echo /nav/safety_status
```

- `running`: fresh command and required inputs; thrust control is active.
- `command_timeout`: no fresh velocity command; zero thrust. This is expected
  after a goal finishes, and does not itself latch disarmed.
- `stale_lidar` / `stale_pose`: required data was too old; zero thrust and latched
  disarm. Even if the stream recovers, the boat requires explicit re-arming.
- `disarmed`: not armed. Check `last_fault` and `last_fault_details` to see whether
  a sensor fault caused it. Successful manual re-arming acknowledges/clears that
  fault from the current status.

The warning `Disarmed: ... {...}` in Terminal 1 now records wall-time and
simulation-time ages and the cloud-pipeline diagnostic. Copy that whole line if
another unexplained stop occurs. More detail is available on `/nav/cloud_status`.

The improved cloud node queues up to eight recent samples while clock/TF data
catches up; it never blocks waiting for a transform, restamps a cloud or reuses
one as a fresh heartbeat. Nav2 keeps the LiDAR-frame points for correct clearing.
The adapter uses `/nav/safety_points`, the same points already transformed to
`nav_base`, so it does not perform a second TF wait/transform.

**Safety timeouts were not increased:** pose is limited to 1 wall second or
0.8 simulated seconds, LiDAR to 3 wall seconds or 1.5 simulated seconds, and
commands to 1 wall second. Stopping thrust is not an instantaneous physical stop;
the boat can coast or drift.

## What is validated

The baseline completed the two forward waypoints `(4,0)` and `(7,0)` in simulation,
and 24 automated conversion/control/queue/profile tests passed. The revised
mission also completed with both GUI windows open. Deliberately pausing the
LiDAR-processing node and pose node, and interrupting velocity commands, each
produced the expected zero-thrust response in live tests. Obstacle detours,
narrow gaps and full collision-clearance acceptance tests are **not yet
validated**. The map's
free interior is an assumed bounded-water test course, not surveyed free space.

See [the baseline test report](results/BASELINE.md) for actual measurements, and
[architecture and implementation details](ARCHITECTURE.md) for frames, sensors,
costmap assumptions, dependencies and safety limits.

Successful simulation is a development milestone, not evidence of readiness for
autonomous operation on the physical boat.
