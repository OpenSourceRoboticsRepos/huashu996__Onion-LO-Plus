# CLAUDE.md

## What this is

Onion-LO++ (ICRA 2026): a LiDAR-only odometry for ROS 1 Noetic. It builds on Onion-LO. Each scan first goes through
"Onion" segmentation: an adaptive vertical/horizontal-resolution grid that classifies points and gives an
`Onion_Factor` (adaptive scale) and a plane ratio. These set the voxel map parameters (registration threshold, planar
threshold, points per voxel) and the downsampling. A Traj-LO-style continuous-time back end then estimates a
piecewise-linear trajectory over short time segments (`seg_interval` ms). Scans with few points or a high plane ratio
count as degenerate: the segment window is doubled. The voxel map comes from KISS-ICP.

## Layout

- `CMakeLists.txt` (root): a symlink to `/opt/ros/noetic/share/catkin/cmake/toplevel.cmake`. The repo is meant to be a catkin `src/` folder.
- `onion-lo++/`: catkin package `onion_lo_plus`, which builds one executable, `onion_lo_plus_node`.
  - `src/ros_main.{hpp,cpp}`: the ROS node. It subscribes to `Onion/lidar_topic`. With `lidar_type: LIVOX` the input is a
    `livox_ros_driver/CustomMsg` converted to absolute per-point time. Any other type takes a PointCloud2 with a
    double `time` field. The node publishes `~odometry`, `~trajectory`, `~frame`, `~local_map` and TF `odom->base_link`.
    With `Map/Save_path: true` it **appends** TUM poses to `onion-lo++/results/Onion.txt` (ROOT_DIR is the package
    source dir). The tracked file already holds an upstream run of 47811 poses.
  - `src/traj_odom.{hpp,cpp}`: `traj::TrajLOdometry::Start()` runs the Onion segmentation, adapts the map parameters,
    segments the scan in time, and does the continuous-time optimisation with marginalisation.
  - `src/map_manager.*`: the voxel hash map (KISS-ICP style, tsl robin_map, TBB).
  - `include/onion/onion.hpp`: the Onion segmentation. `include/trajlo/*`: types from Traj-LO.
  - `config/livox.yaml`: the only config. `launch/livox.launch`: node plus optional rosbag plus rviz.
- `livox_ros_dirver/`: a bundled livox_ros_driver copy. **It is incomplete**: its CMakeLists.txt is missing, so it does not build.
- `include/onion/tbb/`: a vendored TBB source tree. It is not used; the system libtbb is linked, with a hard-coded
  `/usr/lib/x86_64-linux-gnu/libtbb.so.2`.

## Build (native)

Ubuntu 20.04 + Noetic. Install Livox-SDK and livox_ros_driver, then `ros-noetic-sophus libceres-dev libfmt-dev libtbb-dev
liboctomap-dev ros-noetic-octomap-msgs ros-noetic-tf2-sensor-msgs ros-noetic-eigen-conversions libpcl-dev`. Then run `catkin_make`.

## Run

`roslaunch onion_lo_plus livox.launch` and `rosbag play <bag>`. The bag must contain `/livox/lidar` CustomMsg; no IMU is needed.

## Docker (replication)

- `Dockerfile`: FROM `ros:noetic-perception-focal`. It builds Livox-SDK v2.3.0 and the upstream livox_ros_driver v2.6.0
  and this package into `/ws`. It also installs evo for evaluation.
- `docker/demo/run_demo.sh` is the default CMD. It starts roscore, runs `docker/demo/onion_headless.launch` (the node with
  the repo config, no rviz), and plays `$BAG` (default `/data/avia_500ms_indoor.bag`). It waits for the queue to
  drain, then `docker/demo/analyze.py` reports the pose count, timing, Onion_Factor stats, degenerate-scan
  count and start-to-end drift (plus evo APE if `GT=` is given), and prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_data.sh <data>`: downloads the LI-Init Avia bag with gdown.
- `docker/patches/empty_segment_guard.patch`: applied at build time with `git apply`. It adds a one-line
  `if (pc_in.empty()) return;` to `UndistortRawPoints`. Without it the node segfaults (`front()` on an empty vector)
  when a 20 ms time segment has no points; this was seen on the Hilti Hesai bag.
- `docker/demo/time_field_relay.py` + `docker/demo/hilti.yaml` (env `RELAY_FIELD`, `MIN_RANGE`): an adapter for
  PointCloud2 LiDARs. It renames the per-point time field to `time`, applies an optional min-range filter, and logs the
  header stamps, because the node writes uninitialised timestamps in the non-LIVOX path. It was used for the Hilti 2022
  exp14 test, where the odometry diverged after about 9 s (see the replication log).

```
docker build --progress=plain -t osrr/huashu996__onion-lo-plus:demo .
docker run --rm --name osrr_onionlo -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=16 -v <data>:/data osrr/huashu996__onion-lo-plus:demo
```
