# icp

`icp` is an isolated ROS 2 Python package containing the released LocBench V2
point-to-plane ICP localization path. The compact LocBench implementation has
been reorganized and documented around clear responsibilities while preserving
its algorithm and acceptance thresholds.

LocBench release V3 changed only the NDT backend. ICP in that release still
dispatches to the V2 estimator, so this package intentionally uses V2 ICP
rather than the rejected experimental ICP candidates.

## What the estimator does

1. Filters invalid points and ranges outside 2–60 metres.
2. Downsamples scans to 0.3-metre voxels.
3. Uses gyroscope integration as a rotation prior when online LiDAR/IMU
   rotation calibration is observable.
4. Builds a local target from the eight most recent keyframes.
5. Runs robust point-to-plane ICP with 1.2-metre then 0.5-metre correspondence
   limits and 20 iterations per stage.
6. Accepts registrations with at least 0.25 fitness and less than 0.8-metre
   inlier RMSE, subject to bounded correction checks.
7. Publishes `/icp/odom` in the arbitrary local `icp_origin` frame.

Reference `/odom` and GPS do not enter the estimator.

## Build

```bash
cd /home/bhaskar/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select icp
source install/setup.bash
```

## Run live ICP

Start ICP before replaying the bag:

```bash
ros2 launch icp live_icp.launch.py use_sim_time:=true
```

In a second sourced terminal:

```bash
ros2 bag play /absolute/path/to/bag --clock
```

Default topics:

- LiDAR input: `/point_cloud_raw`
- IMU input: `/zed2i/zed_node/imu/data_raw`
- ICP output: `/icp/odom`

## Offline extraction and replay

Create a new sensor cache:

```bash
ros2 run icp icp_pipeline extract \
  /absolute/path/to/bag /absolute/path/to/new_cache
```

Run sensor-only ICP:

```bash
ros2 run icp icp_pipeline run /absolute/path/to/new_cache \
  --run-id first_run --output-root /absolute/path/to/icp_results
```

The replay writes `states.npz`, `trajectory.csv`, `runtime.json`, and
`configuration.json`. Existing run directories are never overwritten.

## Replay bundled trajectories

```bash
ros2 launch icp trajectory_replay.launch.py dataset:=1 speed:=1
ros2 launch icp trajectory_replay.launch.py dataset:=1 speed:=2
ros2 launch icp trajectory_replay.launch.py dataset:=2 speed:=5
```

`speed` accepts any positive multiplier, such as `0.5`, `1`, `2`, or `5`.
The viewer shows the ICP odometry and recorded `/odom` reference side by side
in the trajectory panel, plus XY position error versus elapsed time. The
complete route bounds are reserved before animation, preventing the view from
jumping or clipping as the path grows.

You can also provide another LocBench trajectory CSV:

```bash
ros2 run icp trajectory_viewer \
  --trajectory /absolute/path/to/trajectory.csv \
  --reference /absolute/path/to/reference.csv --speed 2
```

## Evidence boundary

The bundled dataset 1 and dataset 2 trajectories were copied from LocBench's
`final_v3` ICP result directories. Despite that directory name, the verified
release dispatch uses the unchanged V2 estimator for ICP. These are development
recording visualization inputs, not new replays by this package and not
held-out or production accuracy evidence.
