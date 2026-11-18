# Sensor-only navigation audit — 2026-11-18

Pulled upstream `d37946a` with `git pull --ff-only`. Restoring the saved local
changes conflicted in `README.md` and `config/nav2.yaml`. Both were resolved:
upstream 1.0 m/s cruise, click route/goal handling, pivot control and obstacle
logic are retained, alongside local clock/session cleanup and documentation.
No new commit or push was made. Original tracked/untracked work was saved in a
retained Git stash and `/tmp/vrx-sensor-only-pull-20261118-175822.tar.gz` plus patch.

## Findings and changes

GNSS/IMU already supplied the EKF pose, but the click bridge still subscribed to
Gazebo `/world/sydney_regatta/pose/info` to align coordinates. The stock VRX
bridge also subscribed to model pose topics to provide sensor TF. Neither is
needed for sensor-only navigation.

- Removed the ground-truth launch choice and console entry. The old source is
  archived in `nav2_ws/diagnostics/ground_truth_reference.py`, outside the package.
  An obsolete installed console script was moved to `/tmp` as a reversible backup.
- VRX now starts in its supported `sim_mode=sim`: physics/spawn only, without
  its stock bridge or pose broadcaster. The custom bridge carries GNSS, IMU,
  PointCloud2, simulation clock, joint states and thrust commands. Joint states
  describe link geometry; they supply no localization position or velocity.
- Robot-state-publisher reads the generated URDF. Sensor mounting transforms
  are read from `gz sdf -p` output and published as static TF. They are model
  calibration, not sampled world/model poses. Camera sensors remain in the model;
  no camera data enters navigation. GPU LiDAR rendering and source configuration
  are unchanged.
- Position, heading and velocity come only from GNSS/IMU and the EKF model.
  LiDAR supplies obstacle/costmap and stopping information; this is not LiDAR
  odometry. Accelerometer double integration remains disabled.
- Click alignment now uses the initial GNSS datum, initial IMU heading and GPS
  antenna mounting offset, projected against the world's fixed geographic
  reference: WGS84 (-33.724223,150.679736,0), ENU axes, heading zero. These values
  were read from the installed Sydney SDF, not a boat spawn or pose topic.
  `/nav/localization/world_to_map` is a latched TransformStamped message for
  coordinate conversion, not a TF authority or a localization input.
- The click probe was also changed to use that sensor-derived alignment; it
  no longer subscribes to Gazebo poses even for test goal generation.

Simulation clock, fixed robot calibration, a bounded assumed-water map and
user-selected goals are still necessary inputs. Saying "sensor-only" means no
boat ground-truth pose/velocity is used, not that all static configuration or
simulation infrastructure has been removed. The GUI itself renders Gazebo state;
those visualization messages do not feed boat navigation.

## Tests actually performed

- Package build passed. **50 automated tests passed**, including geodetic
  alignment with antenna offsets, tilted water-plane forward/inverse projection,
  quaternion conversion, SDF sensor mounting checks, fail-safe/control tests,
  session cleanup, and regression checks against production Pose_V/ground-truth
  imports/subscriptions and launch choices.
- Installed launch arguments offer only `localization=gps_imu`.
- Fresh headless simulation ran in ROS domain 86 and Gazebo partition
  `vrx_sensor_only_validation`, isolated from normal user sessions.
- Sensor-derived click smoke test rejected an out-of-map click, navigated about
  four metres to a selected destination, received success, then canceled a second
  goal using Stop and confirmed disarming. The client cached an arrival position
  0.939 m from its target; this asynchronous sample is not a precise acceptance
  measurement of the configured 0.8 m Nav2 goal tolerance. No simulator pose
  oracle was used as a test reference. Evidence: `sensor-only-click-20261118.txt`.
- A **20.002 wall-second** graph/TF/clock audit observed 1,740 IMU messages,
  348 GNSS fixes, 125 raw clouds and 335 odometry messages. It saw zero backward
  jumps in 4,350 clock samples. GNSS/IMU freshness was healthy; the boat was
  disarmed with both thrusts zero. At the last cloud status sample, 925 clouds
  had been received, 923 processed, two dropped and none invalid. Mount TF
  hull-to-LiDAR was (0.7,0,1.8) m.
- The graph had no `/nav/ground_truth`, `/wamv/pose`, or `/wamv/pose_static` data
  topics. Direct Gazebo inspection reported **no subscribers** to either
  `/world/sydney_regatta/pose/info` or `/model/wamv/pose`. Navigation subscriptions
  are saved in `sensor-only-audit-20261118.json`. The EKF exposes standard manual
  reset APIs such as `/set_pose`; no producer of those reset inputs was used.
- The independent synthetic-input fail-safe test ran **14.311 wall seconds** in
  DDS domain 87. With EKF output, commands and LiDAR continuing, withholding GNSS
  and then IMU independently caused stale-pose disarm and zero thrust; restoring
  data did not auto-arm. Evidence: `sensor-only-faults-20261118.txt`.

The tests do not establish GUI mouse-picking accuracy, noisy-GNSS robustness,
all obstacle/gap clearances, full-speed endurance or physical-boat readiness.
No new 10-minute endurance test was performed. Simulated IMU orientation and
stock GNSS are more favorable than typical hardware; a real six-axis IMU alone
does not guarantee absolute heading. Datum/clock resets still require restarting
the full navigation session. Original costmap code and recordings are untouched.

Primary references: installed VRX Jazzy launch/model/bridge sources and Sydney
SDF; [Gazebo spherical coordinates](https://gazebosim.org/api/sim/8/spherical_coordinates.html),
[Jazzy robot_localization sensor/frame requirements](https://github.com/cra-ros-pkg/robot_localization/blob/jazzy-devel/doc/preparing_sensor_data.rst).
