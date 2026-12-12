---
venue: ICRA
year: 2026
repo: huashu996__Onion-LO-Plus
url: https://github.com/huashu996/Onion-LO-Plus
commit: 9bb49e0
paper: "Onion-LO++: An Adaptive and Degradation-Resistant Continuous-Time LiDAR Odometry"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/fetch_data.sh, docker/patches/empty_segment_guard.patch, docker/demo/run_demo.sh, docker/demo/onion_headless.launch, docker/demo/analyze.py, docker/demo/time_field_relay.py, docker/demo/hilti.yaml
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded LI-Init Livox Avia bag avia_500ms_indoor.bag (~170-210 MB, Google Drive; local copy reused); extra test on Hilti 2022 exp14_basement_2 (6.3 GB, local copy from another replication) with ground truth
demo: Onion-LO++ node runs headless on a Livox Avia CustomMsg bag at real-time rate, writes TUM trajectory, reports timing, Onion_Factor, start-to-end drift, prints [demo] RESULT
run_command: docker build --progress=plain -t osrr/huashu996__onion-lo-plus:demo . && docker run --rm --name osrr_onionlo -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/huashu996__onion-lo-plus:demo
result: partial
result_detail: "Avia indoor handheld bag (37.7 s): 378/378 scans, 83 ms/scan, start-to-end drift 0.09 m over 12.9 m path, PASS; no ground truth for paper datasets; Hilti 2022 exp14 (Hesai, via adapter) diverges after ~9 s"
fixes: upstream livox_ros_driver v2.6.0 + Livox-SDK v2.3.0 (bundled driver copy lacks CMakeLists.txt); headless launch without rviz; delete tracked results/Onion.txt before runs (node appends); one-line empty-segment guard patch in UndistortRawPoints (segfault); PointCloud2 relay renaming timestamp->time and restoring uninitialised output timestamps for non-Livox input
image_size: 4.6 GB
build_minutes: 3
work_minutes: 40
date: "2026-12-12"
---

## Summary

Onion-LO++ is a LiDAR-only odometry for ROS 1 Noetic. It combines adaptive "Onion" segmentation and downsampling, a
KISS-ICP voxel map and a Traj-LO continuous-time back end. The package builds cleanly in a Noetic Docker image. The
only fix needed was the Livox driver: the bundled copy is incomplete, so the upstream driver is used. On an authors'
group Livox Avia handheld bag (LI-Init, hku-mars) it processes all 378 scans in real time (83 ms/scan for 100 ms
scans). The bag is 37.7 s of strong shaking with 12.9 m of total motion, and the trajectory ends 0.09 m from its start.
FAST-LIO2 with IMU got 0.18-0.30 m on the same bag in an earlier replication. The paper's datasets (Botanic Garden,
GEODE, HILTI 2021, MARS-LVIG, FAST-LIVO2) are large and the repo ships no example bag, config for them or evaluation
scripts, so the paper's accuracy numbers were not reproduced. An extra ground-truth test on Hilti 2022 exp14
(Hesai PandarXT-32, not a paper dataset, fed through an adapter) diverged after about 9 s. Result: **partial**.

## Repository

- `onion-lo++/` is the catkin package `onion_lo_plus`, with a single node `onion_lo_plus_node`. Its source is
  `src/ros_main.*`, `src/traj_odom.*` and `src/map_manager.*`; the Onion segmentation is in
  `include/onion/onion.hpp` and the Traj-LO types are in `include/trajlo/`.
- The only config is `config/livox.yaml` (Livox CustomMsg on `/livox/lidar`). `launch/livox.launch` starts the node plus rviz.
- `livox_ros_dirver/` is a bundled livox_ros_driver copy without its `CMakeLists.txt`, so it cannot be built.
- `results/Onion.txt` is tracked: an upstream run of 47811 TUM poses, stamps from Aug 2022. The node appends to this file.
- There is no dataset, no evaluation script, no Dockerfile and no tests.

## Steps

1. Read the README, CMakeLists, node and config. The dependencies are Livox SDK + driver, Sophus, Ceres, fmt, TBB
   (hard-coded `/usr/lib/x86_64-linux-gnu/libtbb.so.2`), octomap and PCL, all of which focal/noetic apt provides. The
   repo root `CMakeLists.txt` is a symlink to the catkin toplevel; the repo is meant to be a `src/` folder.
2. Dockerfile on `ros:noetic-perception-focal`. It builds Livox-SDK v2.3.0 and clones upstream livox_ros_driver v2.6.0,
   because the bundled copy has no CMakeLists.txt. The apt packages cover the other dependencies. It copies only
   `onion-lo++/` into `/ws/src` and runs `catkin_make`. The first build succeeded with only TBB deprecation warnings,
   in about 3 min in total.
3. Demo: `docker/demo/run_demo.sh` starts roscore and a headless copy of the launch file (repo config, no rviz), then
   plays the bag's `/livox/lidar` at 1x. It waits until the node has written one pose per scan (`Map/Save_path: true`
   appends to `results/Onion.txt`; the tracked file is deleted in the image first). `analyze.py` then reports the
   results. Data: the LI-Init `avia_500ms_indoor.bag` was reused from an earlier (FAST_LIO) replication. The IMU
   in that bag is ignored.
   First run: 378/378 scans, drift 0.096 m, PASS.
4. Extra ground-truth test on the Hilti 2022 exp14_basement_2 bag (local copy from an earlier replication) (Hesai PandarXT-32
   PointCloud2, GT in the IMU frame). The non-LIVOX input path reads a double field named `time`, and Hesai calls it
   `timestamp`. `docker/demo/time_field_relay.py` renames the field and logs the header stamps. They are needed
   because in the non-LIVOX path the node writes `save_timestamp`, which is only set in `livox_handler`, so every
   output stamp is 0. `analyze.py` restores the stamps.
   - The first run diverged around scan 100: poses went to hundreds of km.
   - With a 1.0 m min-range filter in the relay (to drop the rig and operator), APE rmse was 0.28 m over the first 12 s.
     Then the node **segfaulted** (exit -11). gdb showed `UndistortRawPoints` calling `pc_in.front()` on an empty
     time segment. Fix: `docker/patches/empty_segment_guard.patch` adds `if (pc_in.empty()) return;` and is applied
     at build time with `git apply`. Upstream files are untouched.
   - With the patch, the run completes all 740 scans but diverges after about 9.5 s (scan ~95). The same happened
     with voxel_size 0.5 and with raw_point_num 20000. The run is nondeterministic: TBB parallelism, and the unpatched
     run got further. KISS-ICP also failed on this sequence in the DMSA replication (9.18 m APE). This is not a paper
     dataset, the config was not tuned for it, and the input goes through the adapter, so it is reported as a note,
     not as a refutation.
5. Re-ran the default demo with the patched image: identical behaviour (drift 0.092 m). Also tested
   `raw_point_num: 24000`, which matches the Avia's points per scan. With the repo's 72000, every Avia scan is
   flagged `[Degenerate Scene]` and the segment window is doubled. With 24000: 0 degenerate flags, drift 0.102 m,
   PASS.

## Result

```
[demo] bag avia_500ms_indoor.bag: 378 scans on /livox/lidar, playing at rate 1.0
[demo] bag finished after 38 s wall
[demo] poses written: 378 / 378 scans
[demo] duration 37.7 s, path length 12.92 m, max distance from start 0.27 m
[demo] final position [-0.069, -0.061, 0.004], start-to-end drift 0.092 m (0.71 % of path)
[demo] avg processing time per scan: 82.83 ms (Onion segmentation 6.93 ms)
[demo] Onion_Factor (adaptive resolution): min 0.306 median 0.346 max 0.387
[demo] scans flagged '[Degenerate Scene]': 378
[demo] RESULT: PASS
```

Hilti 2022 exp14 (extra, patched image, MIN_RANGE=1.0): 740/740 poses, 23.5 ms/scan, divergence from scan ~95, RESULT: FAIL.
Before the patch the run crashed at scan 122, with APE rmse 0.279 m / max 0.695 m over those first 12 s.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/huashu996__Onion-LO-Plus.git
cd huashu996__Onion-LO-Plus
pip install gdown && docker/fetch_data.sh <data>          # avia_500ms_indoor.bag
docker build --progress=plain -t osrr/huashu996__onion-lo-plus:demo .
docker run --rm --name osrr_onionlo -v <data>:/data osrr/huashu996__onion-lo-plus:demo
# outputs in <data>/out (onion_traj.txt TUM, node.log); options -e BAG=, -e RATE=, -e DRIFT_MAX=, -e GT=, -e CONFIG=
# Hilti 2022 exp14_basement_2 (bag + exp14_basement_2_imu.txt from the Hilti 2022 challenge) in <hilti>:
docker run --rm -v <hilti>:/data -e BAG=/data/exp14_basement_2.bag -e TOPIC=/hesai/pandar -e RELAY_FIELD=timestamp \
  -e MIN_RANGE=1.0 -e CONFIG=/opt/demo/hilti.yaml -e GT=/data/exp14_basement_2_imu.txt -e DRIFT_MAX=100 \
  osrr/huashu996__onion-lo-plus:demo
```
(On hosts where the default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`; the demo is CPU only.)

## Limitations / notes

- No ground truth on the demo bag. The start-to-end drift on a shake-in-place sequence is a sanity metric only. The
  paper's ATE tables were not reproduced, because the repo gives no bags or configs for its datasets and they are
  multi-GB.
- Upstream issues found:
  - The bundled livox_ros_driver lacks CMakeLists.txt.
  - The node appends to the tracked `results/Onion.txt`, so repeated runs mix trajectories.
  - The non-LIVOX path writes uninitialised (0) timestamps.
  - Segfault on an empty time segment (patched here).
  - `raw_point_num` 72000 marks every scan of a 24k-point Avia as degenerate.
  - The README's `fmt`, `eigen` and `livox_sdk` source folders are not in the repo.
- The ROS 1 master runs inside the container (default port), so parallel containers do not interact. ROS_DOMAIN_ID is irrelevant here.
- CPU only; no GPU code.
