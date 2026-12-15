# F1Tenth Vehicle Operations

This runbook consolidates the current team commands for connecting to the Jetson, launching
the ROS 2 stack, validating LiDAR-IMU localization, saving a map, and running pure pursuit.

> Keep the vehicle raised or in a clear test area while bringing up motor control. Be ready to
> stop the control node. Confirm that steering and speed limits match the vehicle configuration.

## 1. Connect to the Jetson

Connect the laptop and Jetson to the same network. On the Jetson, find its address:

```bash
hostname -I
```

From the laptop, connect with the correct Jetson account and IP address:

```bash
ssh <jetson-user>@<jetson-ip>
```

Use the same ROS domain on the Jetson and any ROS 2 laptop/WSL session that monitors
that vehicle. For a two-vehicle session, assign different domains to the Jetsons
(for example, 98 and 99). Set the chosen value in every ROS terminal before starting
nodes, or update the existing export in `~/.bashrc`.

```bash
export ROS_DOMAIN_ID=98  # Example for car A. Use 99 on car B.
```

## 2. Build and source the workspace

```bash
cd ~/newf1_ws
git submodule update --init --recursive
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Run the `source` command in every new terminal.

## 3. Launch the vehicle stack

### Terminal 1: VESC driver, LiDAR, and sensor TF

```bash
cd ~/newf1_ws
source install/setup.bash
VESC_PORT='/dev/serial/by-id/<confirmed-vesc-device>'
ros2 launch my_robot_bringup robot.launch.py vesc_port:="$VESC_PORT"
```

For a separately launched VESC driver, set `start_vesc:=false` on robot bringup. Do not
start a second driver on the same USB device. Keep the drive bridge stopped for the debug
procedure below; the reported Pure Pursuit test did not actuate the vehicle.

`Streaming data` in the driver output indicates that the LiDAR is running. Do not start a
second `urg_node` manually; only one driver process should access the Hokuyo sensor.

### Terminal 4: Cartographer

```bash
cd ~/newf1_ws
source install/setup.bash
ros2 launch my_cartographer_config cartographer.launch.py
```

Confirm that localization is active:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

### Terminal 5: Cartographer-derived motion estimate

```bash
cd ~/newf1_ws
source install/setup.bash
ros2 launch vehicle_state_estimator cartographer_velocity.launch.py
```

The launch file uses the real-car validated settings: a `1.0 s` history window and a
`0.005 m/s` deadband. Confirm all six outputs:

```bash
ros2 topic echo /cartographer_velocity/speed
ros2 topic echo /cartographer_velocity/vx
ros2 topic echo /cartographer_velocity/vy
ros2 topic echo /cartographer_velocity/movement_direction
ros2 topic echo /cartographer_velocity/heading
ros2 topic echo /cartographer_velocity/forward_speed
```

`speed` is always non-negative. `forward_speed` is the map-frame velocity projected onto the
vehicle heading; its sign distinguishes forward and reverse motion. The node log also reports
the wrapped movement-direction-minus-heading difference used in the powered test.

If the estimator stops publishing, first check `map -> base_link`, `/scan`, and
`/sensors/imu/raw`. The estimator intentionally waits when Cartographer has no current TF.

### Terminal 6: Teleoperation

```bash
cd ~/newf1_ws
source install/setup.bash
python3 src/joy_to_vesc.py
```

## 4. Validate the sensor and SLAM pipeline

```bash
ros2 run tf2_ros tf2_echo base_link imu
ros2 topic hz /scan
ros2 topic hz /sensors/imu/raw
ros2 topic info /scan --verbose
ros2 node info /urg_node
ps aux | grep -E "urg_node|urg_node_driver"
ros2 node info /cartographer_node
ros2 run tf2_ros tf2_echo map base_link
ros2 topic list | grep map
ros2 topic hz /map
```

Open RViz 2:

```bash
rviz2
```

Set:

- Fixed Frame: `map`
- Map topic: `/map`
- LaserScan topic: `/scan`
- TF display: enabled

## 5. Save a same-session map

Keep the `.pbstream`, PGM/YAML and generated centerline together under one map version. If the
mapping state is replaced, export a new PGM/YAML and regenerate the centerline from that map.
Select a master-map version for each field session and keep its identity and coordinate origin
the same on both vehicles. When the track geometry changes, collect a fresh map and assign a
new version. Use `cartographer.launch.py` for mapping and `frozen_map.launch.py` to inspect a
saved `.pbstream` and initialize relocalization.

### Prepare the field master map

Start a fresh Cartographer mapping session at the test site. Manually drive slowly through
the required area and revisit observed sections to support loop closure. Leave Pure Pursuit
stopped during mapping. Use RViz to inspect the map and scan overlay when available.

Without RViz, use separate terminals to monitor the live pose and submaps:

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /submap_list
```

Choose a new run directory on the vehicle and keep the same `MAP_DIR` for the save and
conversion commands. Save checkpoints to distinct paths while the trajectory is active.
Include unfinished submaps for checkpoints:

```bash
MAP_DIR="$HOME/maps/field-YYYYMMDD-run1"  # Set a new directory for this run.
mkdir -p "$MAP_DIR"
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$MAP_DIR/lab_checkpoint_01.pbstream', include_unfinished_submaps: true}"
```

After covering the route, query the active trajectory. Replace `0` below if the active ID
differs. Finishing a trajectory stops it from accepting new data. Confirm each service reports
success before running the next command:

```bash
ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates '{}'
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory '{trajectory_id: 0}'
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$MAP_DIR/lab_master.pbstream', include_unfinished_submaps: false}"
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename="$MAP_DIR/lab_master.pbstream" \
  -map_filestem="$MAP_DIR/lab_master" -resolution=0.05
```

Accept the master map after verifying sensor rates, continuous pose, submap updates without
unexpected trajectory resets, successful conversion, complete route coverage and clean map
geometry. Restart in localization-only mode against the saved PBStream and verify consistent
pose recovery before distributing the same map package to the second vehicle. For centerline
generation, use the matching `lab_master.pgm` and `lab_master.yaml` in the next section.
See the [November 20 technical note](research/2026-11-20-research-journal.md) for the results
already observed and the remaining field checks.

### Load and check a frozen map

Stop the mapping launch before starting the frozen-map launch. Select the PBStream that matches
the current layout and record its identity. Both vehicles should use the same saved state.

```bash
MAP_DIR="$HOME/maps/field-YYYYMMDD-run1"  # Directory of the selected map version.
ros2 launch my_cartographer_config frozen_map.launch.py pbstream:="$MAP_DIR/lab_master.pbstream"
```

In another sourced terminal, confirm that the saved trajectory is `FROZEN`, there are no
`ACTIVE` trajectories, and `/map` publishes the expected grid. Query the frozen trajectory to
obtain the first tracking pose. `0` was the historical ID in the report. Use the actual ID
returned by `get_trajectory_states`.

```bash
ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates '{}'
ros2 topic echo /map --field info --once
ros2 service call /trajectory_query cartographer_ros_msgs/srv/TrajectoryQuery '{trajectory_id: 0}'
```

The frozen launch publishes the saved map before live tracking starts. To prepare an explicit
seed, use the first tracking pose from the queried trajectory, a measured `map -> base_link`
startup pose, and the `base_link -> imu` extrinsic from sensor TF. Enter each pose as three
coordinates in metres followed by its full `qx qy qz qw` quaternion. The offline command
prints the `initial_pose` relative to the reference tracking pose:

```bash
read -r reference_pose  # First frozen trajectory pose in map, from trajectory_query.
read -r base_pose       # Measured startup base_link pose in the same map.
read -r imu_extrinsic   # base_link -> imu from tf2_echo base_link imu.
ros2 run my_cartographer_config compute_initial_pose \
  --map-reference="$reference_pose" --map-base="$base_pose" --base-imu="$imu_extrinsic"
```

For a supervised relocalization check, start the sensor streams and leave Pure Pursuit stopped.
Paste the printed JSON pose and replace `0` with the actual frozen trajectory ID in the
[Cartographer `StartTrajectory` request](https://github.com/ros2/cartographer_ros/blob/ros2/cartographer_ros_msgs/srv/StartTrajectory.srv):

```bash
read -r initial_pose
CONFIG_DIR="$(ros2 pkg prefix --share my_cartographer_config)/config"
ros2 service call /start_trajectory cartographer_ros_msgs/srv/StartTrajectory \
  "{configuration_directory: '$CONFIG_DIR', configuration_basename: 'hokuyo_2d_localization.lua', use_initial_pose: true, initial_pose: $initial_pose, relative_to_trajectory_id: 0}"
```

Verify the service succeeded and check `map -> base_link` and the scan overlay before using the
pose downstream. The new field map and synchronized real-data accuracy checks remain pending.
See the [November 27 technical note](research/2026-11-27-research-journal.md) for scope and metrics.

## 6. Generate and inspect the centerline

```bash
MAP_DIR="$HOME/maps/field-YYYYMMDD-run1"  # Use the directory for the selected map.
PYTHONNOUSERSITE=1 ros2 run map_to_centerline generate_centerline --ros-args \
  -p yaml_path:="$MAP_DIR/lab_master.yaml" \
  -p png_path:="$MAP_DIR/lab_master.pgm" \
  -p output_csv:="$MAP_DIR/lab_master_waypoints.csv"
```

Check that the waypoint file contains data:

```bash
head "$MAP_DIR/lab_master_waypoints.csv"
tail "$MAP_DIR/lab_master_waypoints.csv"
wc -l "$MAP_DIR/lab_master_waypoints.csv"
```

The `PYTHONNOUSERSITE=1` workaround uses the compatible system NumPy/OpenCV pair for this
command only. The tested old-map result had 500 numeric waypoints plus one header line; it is
not suitable for a different session. A laboratory map without a closed loop did not yield a
centerline, consistent with this generator's geometry requirements.

Before starting the controller, verify the map provenance and check the overlay:

1. Confirm that the centerline comes from the PGM/YAML exported from the `.pbstream` in use
   for localization.
2. Confirm matching map origins and orientations. A shared `map` frame name alone is insufficient.
3. With RViz fixed to `map`, inspect the saved map, centerline and `map -> base_link` pose together.
   Check that the pose is in the mapped track region and the centerline lies between the expected
   track boundaries.

The November 13 single-vehicle check confirmed these conditions. See the
[technical note](research/2026-11-13-research-journal.md) for the scope of verification.

## 7. Debug pure pursuit

Keep motor actuation disabled and stop teleoperation. Use a centerline generated from the
same saved state used for localization. Redirect the controller output to a debug-only topic:

```bash
cd ~/newf1_ws
source install/setup.bash
MAP_DIR="$HOME/maps/field-YYYYMMDD-run1"  # Use the directory for the localized map.
ros2 run car_control pure_pursuit_tf --ros-args \
  -p waypoint_csv:="$MAP_DIR/lab_master_waypoints.csv" \
  -r /ackermann_cmd:=/debug_ackermann_cmd
```

Inspect `/debug_ackermann_cmd`, the vehicle pose, waypoint markers, target location, and
steering around the full loop. In the reported mismatch the vehicle was near `(0.09, -0.01)` m,
but the target was `(3.13, 8.71)` m and steering reached `0.450` rad. Those results demonstrate
the mismatch, not successful path following. Confirm near targets and non-saturated steering
before a supervised low-speed test; that closed-track test remains pending.

## 8. Bring up two-vehicle communication

On a fresh checkout, initialize the pinned `src/car_v2v` submodule as shown in the build
steps. A vehicle that already cloned it into that path can check its revision with
`git -C src/car_v2v rev-parse HEAD`. The integrated version is
`cb58bc4f33a7bccdf65801378a2a9db5660c7418`.

1. Assign each vehicle its own ROS domain as described above. Use matching ESP-NOW
   `channel` and `group_id` settings on both vehicles. Plug a flashed ESP32-C3 into
   each Jetson and run these checks from the workspace root.

   ```bash
   bash src/car_v2v/setup_car.sh
   source install/setup.bash
   ros2 pkg prefix car_v2v
   ```

2. With the bridge stopped on both cars, run `ros2 run car_v2v link_test` on each car
   and check that both receive peer packets. Stop both link tests before starting the
   bridges, since they use the same USB ports.
3. Load the same frozen map on both vehicles and verify their poses. Use the
   centerline generated from that map on both vehicles. Compare `md5sum` output for
   the two CSVs, then pass the file explicitly on each car. The launch default is
   the workspace's `waypoints.csv`. The on-car setup check reported `98d69a53` for that
   file, whereas the repository copy has hash prefix `a6e57129`.

   ```bash
   ros2 launch car_v2v v2v.launch.py centerline_csv:=/path/to/shared-centerline.csv
   ```

4. Check `ros2 topic echo /v2v/link` for link status, `/v2v/peer_alive` for peer
   presence, and `/v2v/opponent` for the peer state. RViz can show
   `/v2v/opponent_marker`. The bridge marks position, speed, and track progress
   validity separately. Position comes from TF, speed from `nav_msgs/msg/Odometry`
   on `/odom`, and track progress requires a valid pose and centerline.

If you use the optional wheel-odometry comparison node described above, it publishes
`/vesc/odom`. To use that input for V2V, start the bridge with the equivalent parameters
and remap its default odometry topic.

```bash
ros2 run car_v2v v2v_bridge --ros-args \
  --params-file "$(ros2 pkg prefix --share car_v2v)/config/v2v.yaml" \
  -p centerline_csv:=/path/to/shared-centerline.csv \
  -r /odom:=/vesc/odom
```

The on-car setup output confirmed the Humble build, package discovery, and the local
ESP32 firmware response. End-to-end packet exchange and ROS peer-state validation on
this pair of vehicles remain to be checked.

## Troubleshooting quick reference

| Symptom | Check | Likely action |
| --- | --- | --- |
| `/scan` is far below 10 Hz | Publisher count and `urg_node_driver` processes | Stop the duplicate LiDAR driver |
| `/sensors/imu/raw` has no publisher | `ros2 topic info /sensors/imu/raw --verbose` and VESC launch | Start the VESC driver once and confirm the USB path |
| `import cv2` fails with NumPy ABI errors | Check system and user-site NumPy/OpenCV versions | Use `PYTHONNOUSERSITE=1` for centerline generation; avoid global package changes |
| Pure Pursuit target is far away or steering saturates | Compare waypoint bounds to active map and pose | Regenerate from the same PBStream; keep output on the debug topic |
| `base_link` or `imu` frame is missing | `tf2_echo base_link imu` | Rebuild and launch `my_robot_bringup` |
| Cartographer has no IMU subscription | `ros2 node info /cartographer_node` | Confirm the IMU remap and `use_imu_data = true` |
| No `/map` output | Cartographer logs and sensor rates | Restore `/scan`, IMU, and required TF inputs |
| No Cartographer velocity topics | `tf2_echo map base_link` and sensor publishers | Restore Cartographer TF, then restart the estimator |
| Vehicle does not respond | VESC driver, bridge, and topic remap | Confirm both control nodes are active |

## Weekly follow-up: USB, low-speed odometry, and TF

The [October 10 Research Journal](research/2026-10-10-research-journal.md) contains
the architecture, code locations, reasons, full code diffs, historical measurements,
and the next Cartographer-only velocity experiment.

Before starting VESC, identify its USB device rather than assuming `ttyACM1`:

```bash
lsusb
ls -l /dev/serial/by-id/ /dev/serial/by-path/
readlink -f /dev/sensors/hokuyo
udevadm info --query=property --name=/dev/ttyACM1
```

Match the identity and physical device to VESC, then use its confirmed stable path:

```bash
VESC_PORT='/dev/serial/by-id/<confirmed-vesc-device>'
ros2 launch my_robot_bringup robot.launch.py vesc_port:="$VESC_PORT"
```

Omitting `vesc_port` preserves the port in the driver YAML. For a custom driver configuration,
launch the driver separately with `config:=...` and use `start_vesc:=false` for robot bringup.
Do not run `vesc_full_bridge.py` or VESC Tool against the same USB device while the C++
driver is active. The repository udev helper/rules require installation and a verified
device identity before use.

For VESC speed comparison, use a file containing measured `speed_to_erpm_gain` and
`speed_to_erpm_offset`, publish odometry on its own topic, and disable its TF:

```bash
ros2 run vesc_ackermann vesc_to_odom_node --ros-args \
  --params-file vesc_odom_calibrated.yaml \
  -p speed_deadband:=0.05 -p publish_tf:=false \
  -p use_servo_cmd_to_calc_angular_velocity:=false \
  -r odom:=/vesc/odom
```

This speed-only mode avoids waiting for a servo command; it does not estimate steering
angular velocity. Compare a second run with `speed_deadband:=0.0` after stopping the first
node. The default remains 0.05 m/s. The existing XML launch uses placeholder calibration
and enables TF, so use the explicit command above for this experiment.

Cartographer currently owns `map -> odom -> base_link` with `use_odometry = false`.
Confirm both links independently:

```bash
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
```

The implemented velocity node differentiates timestamped `map -> base_link` poses over a
1.0 s window. Global map corrections can affect the estimate. The October 23 powered test
verified all six outputs and identified an opposite forward sign between VESC odometry and
Cartographer. Before fusion, record ERPM, VESC speed, Cartographer speed, and an independent
distance/time reference with ROS timestamps; then align sign, estimate delay, and calibrate the
provisional `speed_to_erpm_gain` value `4614.0`.
